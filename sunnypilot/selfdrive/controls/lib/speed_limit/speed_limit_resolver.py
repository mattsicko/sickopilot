"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import os
import time
from collections import deque

import cereal.messaging as messaging
from cereal import custom
from openpilot.common.constants import CV
from openpilot.common.gps import get_gps_location_service
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD, get_sanitize_int_param
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Policy, OffsetType

SpeedLimitSource = custom.LongitudinalPlanSP.SpeedLimit.Source
SCHOOL_ZONE_MAX_MS = 20.5 * CV.MPH_TO_MS   # LOCAL PATCH: car sign readings <= 20 mph = school zone signs, ignored
SCHOOL_ZONE_KEEP_FLAG = os.path.join(os.getenv("SP_FLAG_DIR", "/data/panda_fw"), "school_zone_signs")

ALL_SOURCES = tuple(SpeedLimitSource.schema.enumerants.values())

# LOCAL PATCH (sickopilot, 2026-12-07, Matt): map data is only trusted with a live, accurate GPS fix. Until then the
# map daemon keeps reporting the road at the LAST saved position (2026-12-07: ~6 min of "2nd Dyke Road 55" after a
# cold start while the car camera read 30/35). Stock's age check compared time.monotonic() with the GPS epoch time,
# so it never fired.
GPS_MAX_AGE_S = 2.0
GPS_MAX_ACC_M = 25.0
GPS_SETTLE_S = 5.0     # after (re)gaining a fix the map daemon still reports the old road for a few seconds
CAR_SIGN_GAP_S = 3.0   # camera blank this long, then a reading (even the same number) = a newly seen sign
# LOCAL PATCH (sickopilot, 2026-12-22, Matt: "it keeps putting me to 45 where the limit is 55, even though the car's
# camera sees 55"): on the SAME named road, a map limit LOWER than the sign the camera is showing waits for the camera
# to read it. Drives ba..113: of 31 such map drops, 16 were later confirmed by a sign (often 0.5-5 km after the map's
# zone began: Best Road 4.9 km, Rt 66 Chatham 1.1 km) and 15 never were (I-787, NY 7, I-90, Columbia Tpk). After a
# turn (heading change > TURN_DEG within TURN_WINDOW_S, slower than TURN_MAX_V at some point) the camera may still
# show the previous road's sign, so the map wins at once as before. Unnamed map roads (ramps) keep the old behaviour. A lower limit AHEAD is not pre-ramped for
# either while the camera shows a higher sign. File FLAG_DIR/map_lower_first = old behaviour.
CAM_CONFIRM_LOWER = not os.path.exists(os.path.join(os.getenv("SP_FLAG_DIR", "/data/panda_fw"), "map_lower_first"))
CAM_CONFIRM_MARGIN = 0.9   # m/s (2 mph): the camera's sign must be at least this much above the map's limit
CAM_CONFIRM_MAX_DROP = 10.5 * CV.MPH_TO_MS   # bigger drops (55 -> 30 village, 55 -> 15 roundabout) apply as before
TURN_DEG = 60.
TURN_WINDOW_S = 12.
TURN_MAX_V = 25. * CV.MPH_TO_MS   # junction turns are slow; a 60 deg bend at speed is the same road


def gps_fix_ok(sm: messaging.SubMaster, service: str) -> bool:
  """fresh (< GPS_MAX_AGE_S), has a fix, horizontal accuracy < GPS_MAX_ACC_M"""
  try:
    g = sm[service]
    if sm.logMonoTime[service] <= 0:
      return False
    age = time.monotonic() - sm.logMonoTime[service] * 1e-9
    return bool(g.hasFix and 0. < g.horizontalAccuracy < GPS_MAX_ACC_M and age < GPS_MAX_AGE_S)
  except Exception:
    return False


class SpeedLimitResolver:
  limit_solutions: dict[custom.LongitudinalPlanSP.SpeedLimit.Source, float]
  distance_solutions: dict[custom.LongitudinalPlanSP.SpeedLimit.Source, float]
  v_ego: float
  speed_limit: float
  speed_limit_last: float
  speed_limit_final: float
  speed_limit_final_last: float
  distance: float
  source: custom.LongitudinalPlanSP.SpeedLimit.Source
  speed_limit_offset: float

  def __init__(self):
    self.params = Params()
    self.frame = -1

    self._gps_location_service = get_gps_location_service(self.params)
    self.limit_solutions = {}  # Store for speed limit solutions from different sources
    self.distance_solutions = {}  # Store for distance to current speed limit start for different sources

    self.policy = self.params.get("SpeedLimitPolicy", return_default=True)
    self.policy = get_sanitize_int_param(
      "SpeedLimitPolicy",
      Policy.min().value,
      Policy.max().value,
      self.params
    )
    self._policy_to_sources_map = {
      Policy.car_state_only: [SpeedLimitSource.car],
      Policy.map_data_only: [SpeedLimitSource.map],
      Policy.car_state_priority: [SpeedLimitSource.car, SpeedLimitSource.map],
      Policy.map_data_priority: [SpeedLimitSource.map, SpeedLimitSource.car],
      Policy.combined: [SpeedLimitSource.car, SpeedLimitSource.map],
    }
    self.source = SpeedLimitSource.none
    self.gps_ok = False
    self._gps_ok_frames = 0
    self.ahead_limit = 0.   # LOCAL PATCH: next map limit on this road (m/s, higher or lower), 0 = none / unknown
    self.ahead_dist = 0.    # metres to where it starts
    # LOCAL PATCH: newest change wins between the car's sign camera and the map (priority policies). Last non-zero
    # value seen from each source; the source whose value changed most recently is in charge while it has a limit.
    self._seen = {SpeedLimitSource.car: 0., SpeedLimitSource.map: 0.}
    self._latest = SpeedLimitSource.none
    self._car_blank_frames = 0
    self._map_held = False
    self._hdg = deque(maxlen=int(TURN_WINDOW_S) + 1)   # GPS bearing once a second
    self._road_named = False
    for source in ALL_SOURCES:
      self._reset_limit_sources(source)

    self.is_metric = self.params.get_bool("IsMetric")
    self.offset_type = get_sanitize_int_param(
      "SpeedLimitOffsetType",
      OffsetType.min().value,
      OffsetType.max().value,
      self.params
    )
    self.offset_value = self.params.get("SpeedLimitValueOffset", return_default=True)

    self.speed_limit = 0.
    self.speed_limit_last = 0.
    self.speed_limit_final = 0.
    self.speed_limit_final_last = 0.
    self.speed_limit_offset = 0.

  def update_speed_limit_states(self) -> None:
    self.speed_limit_final = self.speed_limit + self.speed_limit_offset

    if self.speed_limit > 0.:
      self.speed_limit_last = self.speed_limit
      self.speed_limit_final_last = self.speed_limit_final

  @property
  def speed_limit_valid(self) -> bool:
    return self.speed_limit > 0.

  @property
  def speed_limit_last_valid(self) -> bool:
    return self.speed_limit_last > 0.

  def update_params(self):
    if self.frame % int(PARAMS_UPDATE_PERIOD / DT_MDL) == 0:
      self.policy = self.params.get("SpeedLimitPolicy", return_default=True)
      self.is_metric = self.params.get_bool("IsMetric")
      self.offset_type = self.params.get("SpeedLimitOffsetType", return_default=True)
      self.offset_value = self.params.get("SpeedLimitValueOffset", return_default=True)

  def _get_speed_limit_offset(self) -> float:
    if self.offset_type == OffsetType.off:
      return 0
    elif self.offset_type == OffsetType.fixed:
      return float(self.offset_value * (CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS))
    elif self.offset_type == OffsetType.percentage:
      return float(self.offset_value * 0.01 * self.speed_limit)
    else:
      raise NotImplementedError("Offset not supported")

  def _reset_limit_sources(self, source: custom.LongitudinalPlanSP.SpeedLimit.Source) -> None:
    self.limit_solutions[source] = 0.
    self.distance_solutions[source] = 0.

  def _get_from_car_state(self, sm: messaging.SubMaster) -> None:
    self._reset_limit_sources(SpeedLimitSource.car)
    car_limit = sm['carStateSP'].speedLimit
    # LOCAL PATCH (sickopilot, 2026-12-05, Matt): the car's sign camera reads school-zone signs (15/20 mph) as the limit,
    # but they only apply while the light flashes, which it can't tell. Readings at or below SCHOOL_ZONE_MAX_MS are
    # ignored (the last real limit stays in force via speed_limit_last). File FLAG_DIR/school_zone_signs = keep them.
    if 0. < car_limit <= SCHOOL_ZONE_MAX_MS and not os.path.exists(SCHOOL_ZONE_KEEP_FLAG):
      car_limit = 0.
    self.limit_solutions[SpeedLimitSource.car] = car_limit
    self.distance_solutions[SpeedLimitSource.car] = 0.

  def _get_from_map_data(self, sm: messaging.SubMaster) -> None:
    self._reset_limit_sources(SpeedLimitSource.map)
    self.ahead_limit, self.ahead_dist = 0., 0.
    self._process_map_data(sm)

  def _process_map_data(self, sm: messaging.SubMaster) -> None:
    map_data = sm['liveMapDataSP']

    # LOCAL PATCH: no live fix (or only just regained) = the map position is stale; use the car's sign camera only
    self._gps_ok_frames = self._gps_ok_frames + 1 if gps_fix_ok(sm, self._gps_location_service) else 0
    self.gps_ok = self._gps_ok_frames > 0 and self._gps_ok_frames * DT_MDL >= GPS_SETTLE_S
    if not self.gps_ok:
      return

    speed_limit = map_data.speedLimit if map_data.speedLimitValid else 0.
    next_speed_limit = map_data.speedLimitAhead if map_data.speedLimitAheadValid else 0.
    name = getattr(map_data, "roadName", "")
    self._road_named = isinstance(name, str) and name.strip() != ""

    self._calculate_map_data_limits(sm, speed_limit, next_speed_limit)

  def _calculate_map_data_limits(self, sm: messaging.SubMaster, speed_limit: float, next_speed_limit: float) -> None:
    map_data = sm['liveMapDataSP']

    # LOCAL PATCH: age of the MAP message (~1 Hz), not of the GPS fix (10 Hz, always fresh) - stock under-counted
    # how far we drove since the map daemon measured the distance by up to ~1 s of travel
    distance_since_fix = self.v_ego * max(0., time.monotonic() - sm.logMonoTime['liveMapDataSP'] * 1e-9)
    distance_to_speed_limit_ahead = max(0., map_data.speedLimitAheadDistance - distance_since_fix)

    self.limit_solutions[SpeedLimitSource.map] = speed_limit
    self.distance_solutions[SpeedLimitSource.map] = 0.

    # LOCAL PATCH (sickopilot, 2026-12-07, Matt): the lower limit ahead is handed to limit_speed (Drive at My Speed),
    # which plans a smooth coast-down to arrive at the new speed at the sign. Stock switched the limit itself early
    # (when 1 m/s^2 from v_ego to the raw limit would just make it), which also moved the on-screen sign early.
    # 2026-12-14: higher limits too (limit_speed ramps both ways, 5 s before to 5 s after the sign)
    if next_speed_limit > 0. and abs(next_speed_limit - speed_limit) > 0.3:
      if not (next_speed_limit < speed_limit and self._camera_should_confirm(next_speed_limit)):
        self.ahead_limit, self.ahead_dist = next_speed_limit, distance_to_speed_limit_ahead

  def _track_heading(self, sm: messaging.SubMaster) -> None:
    if self.frame % int(1. / DT_MDL) != 0:
      return
    try:
      g = sm[self._gps_location_service]
      b, v = g.bearingDeg, g.speed
      if isinstance(b, float) and isinstance(v, float) and v > 1. and g.hasFix:
        self._hdg.append((b, v))
    except Exception:
      pass

  def _turned_recently(self) -> bool:
    if len(self._hdg) < 2:
      return False
    last = self._hdg[-1][0]
    return min(v for _, v in self._hdg) < TURN_MAX_V and \
      any(abs((last - b + 180.) % 360. - 180.) > TURN_DEG for b, _ in self._hdg)

  def _camera_should_confirm(self, map_limit: float) -> bool:
    """LOCAL PATCH (2026-12-22): a map limit this low on the road we're on waits for the camera to read it"""
    car = self.limit_solutions.get(SpeedLimitSource.car, 0.)
    return (CAM_CONFIRM_LOWER and self.policy in (Policy.car_state_priority, Policy.map_data_priority)
            and map_limit + CAM_CONFIRM_MARGIN < car <= map_limit + CAM_CONFIRM_MAX_DROP and self._road_named
            and not self._turned_recently())

  def _get_source_solution_according_to_policy(self) -> custom.LongitudinalPlanSP.SpeedLimit.Source:
    sources_for_policy = self._policy_to_sources_map[self.policy]

    if self.policy in (Policy.car_state_priority, Policy.map_data_priority):
      return self._newest_source(sources_for_policy)

    if self.policy != Policy.combined:
      # They are ordered in the order of preference, so we pick the first that's non-zero
      for source in sources_for_policy:
        if self.limit_solutions[source] > 0.:
          return source
      return SpeedLimitSource.none

    sources_with_limits = [(s, limit) for s, limit in [(s, self.limit_solutions[s]) for s in sources_for_policy] if limit > 0.]
    if sources_with_limits:
      return min(sources_with_limits, key=lambda x: x[1])[0]

    return SpeedLimitSource.none

  def _newest_source(self, preference: list) -> custom.LongitudinalPlanSP.SpeedLimit.Source:
    """LOCAL PATCH (sickopilot, 2026-12-07, Matt): whenever the car's sign camera or the map reports a NEW limit, that
    one takes over at once. The camera can hang on to the previous road's sign after a turn (the map changes, so the
    map wins); the map can miss a sign (the camera changes, so it wins). A source dropping out (0) or coming back
    with the same value is not a change, except a camera reading after CAR_SIGN_GAP_S of no sign (a new sign that
    happens to show the same number). Same-frame changes: the policy's preferred source wins."""
    if self.limit_solutions[SpeedLimitSource.car] > 0.:
      if self._car_blank_frames * DT_MDL >= CAR_SIGN_GAP_S:
        self._seen[SpeedLimitSource.car] = 0.
      self._car_blank_frames = 0
    else:
      self._car_blank_frames += 1
    if self._map_held and self._turned_recently():   # turned onto another road: the map's limit applies
      self._map_held = False
      if self.limit_solutions[SpeedLimitSource.map] > 0.:
        self._latest = SpeedLimitSource.map
    for s in reversed(preference):   # preferred source processed last so it wins ties
      v = self.limit_solutions[s]
      if v > 0. and abs(v - self._seen[s]) > 0.1:
        self._seen[s] = v
        if s == SpeedLimitSource.map and self._camera_should_confirm(v):
          self._map_held = True                     # lower map limit on the same road: the camera's sign stays
          self._latest = SpeedLimitSource.car
        else:
          if s == SpeedLimitSource.map or v <= self._seen[SpeedLimitSource.map] + CAM_CONFIRM_MARGIN:
            self._map_held = False
          self._latest = s
    if self._latest in preference and self.limit_solutions[self._latest] > 0.:
      return self._latest
    for s in preference:
      if self.limit_solutions[s] > 0.:
        return s
    return SpeedLimitSource.none

  def _resolve_limit_sources(self, sm: messaging.SubMaster) -> tuple[float, float, custom.LongitudinalPlanSP.SpeedLimit.Source]:
    """Get limit solutions from each data source"""
    self._track_heading(sm)
    self._get_from_car_state(sm)
    self._get_from_map_data(sm)

    source = self._get_source_solution_according_to_policy()
    speed_limit = self.limit_solutions[source] if source else 0.
    distance = self.distance_solutions[source] if source else 0.

    return speed_limit, distance, source

  def update(self, v_ego: float, sm: messaging.SubMaster) -> None:
    self.v_ego = v_ego
    self.update_params()

    self.speed_limit, self.distance, self.source = self._resolve_limit_sources(sm)
    self.speed_limit_offset = self._get_speed_limit_offset()

    self.update_speed_limit_states()

    self.frame += 1
