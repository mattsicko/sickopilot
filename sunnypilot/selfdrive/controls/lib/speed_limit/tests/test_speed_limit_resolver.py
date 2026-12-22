"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import random
import time

import pytest
from pytest_mock import MockerFixture

from cereal import custom

from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_resolver import SpeedLimitResolver, ALL_SOURCES, \
  GPS_MAX_AGE_S, GPS_MAX_ACC_M
import openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_resolver as resolver_mod


@pytest.fixture(autouse=True)
def _no_gps_settle(monkeypatch):
  monkeypatch.setattr(resolver_mod, "GPS_SETTLE_S", 0.)
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Policy

SpeedLimitSource = custom.LongitudinalPlanSP.SpeedLimit.Source


def create_mock(properties, mocker: MockerFixture):
  mock = mocker.MagicMock()
  for _property, value in properties.items():
    setattr(mock, _property, value)
  return mock


def setup_sm_mock(mocker: MockerFixture):
  cruise_speed_limit = random.uniform(10, 120)  # above the school-zone filter (<= 20.5 mph ignored)
  live_map_data_limit = random.uniform(0, 120)

  car_state = create_mock({
    'gasPressed': False,
    'brakePressed': False,
    'standstill': False,
  }, mocker)
  car_state_sp = create_mock({
    'speedLimit': cruise_speed_limit,
  }, mocker)
  live_map_data = create_mock({
    'speedLimit': live_map_data_limit,
    'speedLimitValid': True,
    'speedLimitAhead': 0.,
    'speedLimitAheadValid': 0.,
    'speedLimitAheadDistance': 0.,
  }, mocker)
  gps_data = create_mock({
    'unixTimestampMillis': time.time() * 1e3,
    'hasFix': True,
    'horizontalAccuracy': 5.0,
  }, mocker)
  sm_mock = mocker.MagicMock()
  sm_mock.__getitem__.side_effect = lambda key: {
    'carState': car_state,
    'liveMapDataSP': live_map_data,
    'carStateSP': car_state_sp,
    'gpsLocation': gps_data,
  }[key]
  sm_mock.logMonoTime = {'gpsLocation': int(time.monotonic() * 1e9), 'liveMapDataSP': int(time.monotonic() * 1e9)}
  return sm_mock


parametrized_policies = pytest.mark.parametrize(
  "policy, sm_key, function_key", [
    (Policy.car_state_only, 'carStateSP', SpeedLimitSource.car),
    (Policy.car_state_priority, 'carStateSP', SpeedLimitSource.car),
    (Policy.map_data_only, 'liveMapDataSP', SpeedLimitSource.map),
    (Policy.map_data_priority, 'liveMapDataSP', SpeedLimitSource.map),
  ],
  ids=lambda val: val.name if hasattr(val, 'name') else str(val)
)


@pytest.mark.parametrize("resolver_class", [SpeedLimitResolver])
class TestSpeedLimitResolverValidation:

  @pytest.mark.parametrize("policy", list(Policy), ids=lambda policy: policy.name)
  def test_initial_state(self, resolver_class, policy):
    resolver = resolver_class()
    resolver.policy = policy
    for source in ALL_SOURCES:
      if source in resolver.limit_solutions:
        assert resolver.limit_solutions[source] == 0.
        assert resolver.distance_solutions[source] == 0.

  @parametrized_policies
  def test_resolver(self, resolver_class, policy, sm_key, function_key, mocker: MockerFixture):
    resolver = resolver_class()
    resolver.policy = policy
    sm_mock = setup_sm_mock(mocker)
    source_speed_limit = sm_mock[sm_key].speedLimit

    # Assert the resolver
    resolver.update(source_speed_limit, sm_mock)
    assert resolver.speed_limit == source_speed_limit
    assert resolver.source == ALL_SOURCES[function_key]

  def test_resolver_combined(self, resolver_class, mocker: MockerFixture):
    resolver = resolver_class()
    resolver.policy = Policy.combined
    sm_mock = setup_sm_mock(mocker)
    socket_to_source = {'carStateSP': SpeedLimitSource.car, 'liveMapDataSP': SpeedLimitSource.map}
    minimum_key, minimum_speed_limit = min(
      ((key, sm_mock[key].speedLimit) for key in
       socket_to_source.keys()), key=lambda x: x[1])

    # Assert the resolver
    resolver.update(minimum_speed_limit, sm_mock)
    assert resolver.speed_limit == minimum_speed_limit
    assert resolver.source == socket_to_source[minimum_key]

  @parametrized_policies
  def test_parser(self, resolver_class, policy, sm_key, function_key, mocker: MockerFixture):
    resolver = resolver_class()
    resolver.policy = policy
    sm_mock = setup_sm_mock(mocker)
    source_speed_limit = sm_mock[sm_key].speedLimit

    # Assert the parsing
    resolver.update(source_speed_limit, sm_mock)
    assert resolver.limit_solutions[ALL_SOURCES[function_key]] == source_speed_limit
    assert resolver.distance_solutions[ALL_SOURCES[function_key]] == 0.

  @pytest.mark.parametrize("policy", list(Policy), ids=lambda policy: policy.name)
  def test_resolve_interaction_in_update(self, resolver_class, policy, mocker: MockerFixture):
    v_ego = 50
    resolver = resolver_class()
    resolver.policy = policy

    sm_mock = setup_sm_mock(mocker)
    resolver.update(v_ego, sm_mock)

    # After resolution
    assert resolver.speed_limit is not None
    assert resolver.distance is not None
    assert resolver.source is not None

  @pytest.mark.parametrize("policy", list(Policy), ids=lambda policy: policy.name)
  def test_old_map_data_ignored(self, resolver_class, policy, mocker: MockerFixture):
    resolver = resolver_class()
    resolver.policy = policy
    sm_mock = setup_sm_mock(mocker)
    sm_mock.logMonoTime = {'gpsLocation': int((time.monotonic() - 2 * GPS_MAX_AGE_S) * 1e9), 'liveMapDataSP': 0}
    resolver._get_from_map_data(sm_mock)
    assert resolver.limit_solutions[SpeedLimitSource.map] == 0.
    assert resolver.distance_solutions[SpeedLimitSource.map] == 0.

  @pytest.mark.parametrize("fix, acc", [(False, 5.0), (True, GPS_MAX_ACC_M + 1)])
  def test_map_ignored_without_good_fix(self, resolver_class, fix, acc, mocker: MockerFixture):
    resolver = resolver_class()
    resolver.policy = Policy.map_data_priority
    sm_mock = setup_sm_mock(mocker)
    sm_mock['gpsLocation'].hasFix = fix
    sm_mock['gpsLocation'].horizontalAccuracy = acc
    sm_mock['carStateSP'].speedLimit = 15.6   # 35 mph
    resolver.update(20., sm_mock)
    assert resolver.limit_solutions[SpeedLimitSource.map] == 0.
    assert resolver.source == SpeedLimitSource.car
    assert resolver.speed_limit == 15.6


@pytest.mark.parametrize("policy", [Policy.map_data_priority, Policy.car_state_priority])
def test_newest_change_wins(policy, mocker: MockerFixture):
  resolver = SpeedLimitResolver()
  resolver.policy = policy
  sm = setup_sm_mock(mocker)
  car, mp = sm['carStateSP'], sm['liveMapDataSP']

  def step(car_v, map_v):
    car.speedLimit, mp.speedLimit = car_v, map_v
    sm.logMonoTime = {'gpsLocation': int(time.monotonic() * 1e9), 'liveMapDataSP': int(time.monotonic() * 1e9)}
    resolver.update(20., sm)
    return round(resolver.speed_limit, 1), resolver.source

  # both new on the first frame: the policy's preferred source
  pref = SpeedLimitSource.map if policy == Policy.map_data_priority else SpeedLimitSource.car
  assert step(24.6, 20.1)[1] == pref
  # camera holds the old road's 55 after a turn, map changes to 35: map wins
  assert step(24.6, 15.6) == (15.6, SpeedLimitSource.map)
  # camera reads a new sign (40): camera wins, map unchanged
  assert step(17.9, 15.6) == (17.9, SpeedLimitSource.car)
  # map drops out and comes back with the same value: not a change, camera stays
  assert step(17.9, 0.) == (17.9, SpeedLimitSource.car)
  assert step(17.9, 15.6) == (17.9, SpeedLimitSource.car)
  # camera loses its sign: fall back to the map; it blinks back with the same 40 and it was newest: camera again
  assert step(0., 15.6) == (15.6, SpeedLimitSource.map)
  assert step(17.9, 15.6) == (17.9, SpeedLimitSource.car)
  # map changes to 30 (turned onto a new road): map
  assert step(17.9, 13.4) == (13.4, SpeedLimitSource.map)
  # camera blinks out briefly and shows the same 40 again: not a change, map stays
  assert step(0., 13.4) == (13.4, SpeedLimitSource.map)
  assert step(17.9, 13.4) == (13.4, SpeedLimitSource.map)
  # camera blank for > 3 s, then a sign with the same number: a new sign, camera wins
  for _ in range(70):
    step(0., 13.4)
  assert step(17.9, 13.4) == (17.9, SpeedLimitSource.car)
  # map changes to 45: map
  assert step(17.9, 20.1) == (20.1, SpeedLimitSource.map)


def test_map_waits_for_steady_fix(mocker: MockerFixture, monkeypatch):
  monkeypatch.setattr(resolver_mod, "GPS_SETTLE_S", 5.)
  resolver = SpeedLimitResolver()
  resolver.policy = Policy.map_data_priority
  sm = setup_sm_mock(mocker)
  sm['carStateSP'].speedLimit = 15.6
  sm['liveMapDataSP'].speedLimit = 24.6
  for i in range(110):   # 5.5 s at 20 Hz
    sm.logMonoTime = {'gpsLocation': int(time.monotonic() * 1e9), 'liveMapDataSP': int(time.monotonic() * 1e9)}
    resolver.update(20., sm)
    if i < 95:
      assert resolver.source == SpeedLimitSource.car
  assert resolver.source == SpeedLimitSource.map


def test_lower_limit_ahead_is_reported_not_switched(mocker: MockerFixture):
  resolver = SpeedLimitResolver()
  resolver.policy = Policy.map_data_priority
  sm = setup_sm_mock(mocker)
  mp = sm['liveMapDataSP']
  mp.speedLimit, mp.speedLimitAhead, mp.speedLimitAheadValid, mp.speedLimitAheadDistance = 20.1, 17.9, True, 30.
  sm['carStateSP'].speedLimit = 0.
  resolver.update(22.3, sm)
  assert resolver.speed_limit == 20.1                     # current limit stays until the sign
  assert resolver.ahead_limit == 17.9
  assert 0. < resolver.ahead_dist <= 30.
  mp.speedLimitAhead = 24.6                                # a HIGHER limit ahead is reported too (2026-12-14 ramps)
  resolver.update(22.3, sm)
  assert resolver.ahead_limit == 24.6
  mp.speedLimitAhead = 20.1                                # same as now: nothing ahead
  resolver.update(22.3, sm)
  assert resolver.ahead_limit == 0.



def test_lower_map_limit_on_same_road_waits_for_the_camera(mocker: MockerFixture, monkeypatch):
  """2026-12-22 (Matt): the map says 45 where the sign (and the car's camera) say 55 - keep 55 until the camera reads
  a lower sign; after a junction turn the map wins at once (the camera may still show the old road's sign)."""
  monkeypatch.setattr(resolver_mod, "CAM_CONFIRM_LOWER", True)
  resolver = SpeedLimitResolver()
  resolver.policy = Policy.map_data_priority
  sm = setup_sm_mock(mocker)
  car, mp, gps = sm['carStateSP'], sm['liveMapDataSP'], sm['gpsLocation']
  mp.roadName = "Whitechurch Road"
  gps.bearingDeg, gps.speed = 90., 24.

  def step(car_v, map_v, ahead=0., n=1):
    car.speedLimit, mp.speedLimit = car_v, map_v
    mp.speedLimitAhead, mp.speedLimitAheadValid, mp.speedLimitAheadDistance = ahead, ahead > 0, 150.
    for _ in range(n):
      sm.logMonoTime = {'gpsLocation': int(time.monotonic() * 1e9), 'liveMapDataSP': int(time.monotonic() * 1e9)}
      resolver.update(float(gps.speed), sm)
    return round(resolver.speed_limit, 1), resolver.source

  assert step(24.6, 24.6, n=40) == (24.6, SpeedLimitSource.map)
  step(24.6, 24.6, ahead=20.1)
  assert resolver.ahead_limit == 0.                       # camera shows 55: no coast-down for the map's 45 ahead
  assert step(24.6, 20.1, n=100) == (24.6, SpeedLimitSource.car)   # map 45, camera 55, same road: 55
  assert step(24.6, 20.1, n=40) == (24.6, SpeedLimitSource.car)    # gentle bend at speed is not a turn
  gps.bearingDeg = 140.
  assert step(24.6, 20.1, n=40) == (24.6, SpeedLimitSource.car)
  assert step(20.1, 20.1) == (20.1, SpeedLimitSource.car)  # camera reads the 45 sign: 45
  # higher map limit is not held back (the camera can hang on to an old low sign)
  assert step(20.1, 24.6)[0] == 24.6
  # junction turn (slow, 90 deg) onto a 35 road while the camera still shows 55: the map wins
  assert step(24.6, 24.6, n=40)[0] == 24.6
  gps.speed = 6.
  gps.bearingDeg = 230.
  step(24.6, 24.6, n=20)
  gps.speed = 15.
  assert step(24.6, 15.6) == (15.6, SpeedLimitSource.map)


def test_lower_map_limit_on_unnamed_road_still_wins(mocker: MockerFixture, monkeypatch):
  """exit ramps are unnamed in the map: the ramp's lower limit applies as before"""
  monkeypatch.setattr(resolver_mod, "CAM_CONFIRM_LOWER", True)
  resolver = SpeedLimitResolver()
  resolver.policy = Policy.map_data_priority
  sm = setup_sm_mock(mocker)
  car, mp, gps = sm['carStateSP'], sm['liveMapDataSP'], sm['gpsLocation']
  mp.roadName, gps.bearingDeg, gps.speed = "", 90., 24.
  for car_v, map_v in ((24.6, 24.6), (24.6, 13.4)):
    car.speedLimit, mp.speedLimit = car_v, map_v
    sm.logMonoTime = {'gpsLocation': int(time.monotonic() * 1e9), 'liveMapDataSP': int(time.monotonic() * 1e9)}
    resolver.update(24., sm)
  assert (round(resolver.speed_limit, 1), resolver.source) == (13.4, SpeedLimitSource.map)
