"""
LOCAL PATCH (sickopilot, 2026-12-04): drive at your own chosen speed for each posted speed limit.

Flag `limit_speed` in FLAG_DIR turns it on. The table (posted limit mph -> speed to drive mph) lives in
FLAG_DIR/speed_table.json and is edited from Settings > Cruise > Speed Limit. Missing entries default to limit + 5.

How it drives:
  - limit known (car sign camera and/or offline map, per Speed Limit Source): target = table[limit]; limits between
    table steps are interpolated. Your MAX (the car's set speed) is still the ceiling - set it high.
  - no limit known: nothing changes (MAX as usual).
  - a new limit takes effect after 0.25 s (filters one-frame sign/map flicker). It was 2 s until 2026-12-06: Matt
    noticed the car waited a few seconds after every limit change before speeding up or slowing down.
  - slowing for a lower limit is smooth: the target handed to the planner is never more than 2 m/s below the
    current speed (~-0.6 m/s^2 braking; was 1 m/s = ~-0.34, half as fast to shed speed).
  - a limit change (2026-12-14, Matt): the target moves steadily from the old speed to the new one over RAMP_S s
    before to RAMP_S s after the sign (halfway at the sign), up or down. Needs the map to know the change is coming
    (same road, GPS fix); a change only seen as it happens (camera, map without warning) ramps over the RAMP_S s after.
    Replaced the 2026-12-10 coast-down below:
  - (old) a LOWER limit the map knows is coming (same road, GPS fix): a planned coast-down at ~PRE_DECEL m/s^2 so the car
    reaches the new speed at the sign instead of starting there (2026-12-07, Matt: "start slowing sooner, smooth").
    The camera can't see signs early, so this needs the map; at the sign the normal rules above take over.
  - the gas pedal overrides as usual.
Writes the active target (mph) to /dev/shm/sp_limit_speed for the driving screen ("" when not active).
"""
import json
import os

import numpy as np

FLAG_DIR = os.getenv("SP_FLAG_DIR", "/data/panda_fw")
FLAG = os.path.join(FLAG_DIR, "limit_speed")
TABLE_FILE = os.path.join(FLAG_DIR, "speed_table.json")
STATE_FILE = os.getenv("SP_LIMIT_SPEED_FILE", "/dev/shm/sp_limit_speed")
LIMITS_MPH = (15, 20, 25, 30, 35, 40, 45, 50, 55, 60, 65, 70, 75, 80)
MPH = 0.44704
SETTLE_S = 0.25
DOWN_STEP_MS = 2.0
V_CRUISE_UNSET = 255.0
PRE_DECEL = 0.5      # m/s^2 planned coast-down for a lower limit ahead
PRE_HOLD_S = 5.0     # keep a lower-limit-ahead warning through short map dropouts (distance counted down by speed)
RAMP_S = 5.0         # Matt: start applying the new limit 5 s before the change, finish 5 s after
RAMP_LEAD_S = 2.5    # the car trails a moving speed target by ~2-3 s (MPC + brakes): run the ramp this far ahead so the
                     # CAR's speed changes over -5..+5 s (sims: target-on-time gave car -2.8..+8 s)
RAMP_HOLD_S = 10.0   # map warned of a change that never came (turned off / map lag): keep the new speed this long, then ramp back
PRE_LEAD_S = 3.0     # s of travel added: planner + brake response, so the slowing is done AT the sign (sim-tuned)


def default_speed(limit_mph: int) -> int:
  return limit_mph + 5


def read_table() -> dict[int, int]:
  table = {lim: default_speed(lim) for lim in LIMITS_MPH}
  try:
    with open(TABLE_FILE) as f:
      for k, v in json.load(f).items():
        if int(k) in table:
          table[int(k)] = int(v)
  except (OSError, ValueError, TypeError, AttributeError):
    pass
  return table


def write_entry(limit_mph: int, speed_mph: int) -> None:
  table = read_table()
  table[int(limit_mph)] = int(speed_mph)
  tmp = TABLE_FILE + ".tmp"
  with open(tmp, "w") as f:
    json.dump({str(k): v for k, v in sorted(table.items())}, f)
  os.replace(tmp, TABLE_FILE)


def speed_for_limit(limit_mph: float, table: dict[int, int]) -> float:
  xs = sorted(table)
  return float(np.interp(limit_mph, xs, [table[x] for x in xs]))


class LimitSpeed:
  def __init__(self):
    self.enabled = False
    self.table = read_table()
    self.target_mph = None        # adopted target
    self._cand = None
    self._cand_t = 0.0
    self._last_read = -1e9
    self._written = None
    self.output_v_target = V_CRUISE_UNSET
    self._ahead = None   # (limit m/s, distance m, time) of the last limit-ahead warning
    self._tr = None      # ramp: [v_from, v_to, t_start, t_end, anticipated, t_sign] (m/s, s)
    self._v_out_level = None   # where the target is now (ramp value), for starting the next ramp without a step

  def _reload(self, now):
    if now - self._last_read > 2.0:
      self._last_read = now
      self.enabled = os.path.exists(FLAG)
      self.table = read_table()

  def _ramp_value(self, now):
    v_from, v_to, t0, t1 = self._tr[:4]
    f = min(max((now - t0) / max(t1 - t0, 0.1), 0.0), 1.0)
    return v_from + (v_to - v_from) * f

  def update(self, limit_ms: float, v_ego: float, long_active: bool, now: float,
             ahead_ms: float = 0.0, ahead_dist: float = 0.0) -> float:
    self._reload(now)
    if ahead_ms > 0:
      self._ahead = (ahead_ms, ahead_dist, now)
    elif self._ahead is not None:   # map dropout: keep the warning a few seconds, counting the distance down
      a_lim, a_d, a_t = self._ahead
      if now - a_t > PRE_HOLD_S:
        self._ahead = None
      else:
        ahead_ms, ahead_dist = a_lim, max(0.0, a_d - v_ego * (now - a_t))
    prev = self.target_mph
    if not self.enabled or limit_ms <= 0:
      self.target_mph = None
      self._cand = None
    else:
      want = round(speed_for_limit(limit_ms / MPH, self.table))
      if self.target_mph is None and self._cand is None:
        self._cand, self._cand_t = want, now
      if want != self._cand:
        self._cand, self._cand_t = want, now
      if want != self.target_mph and now - self._cand_t >= SETTLE_S:
        self.target_mph = want
    if self.target_mph is None:
      self._tr, self._v_out_level = None, None
    else:
      v_cur = self.target_mph * MPH
      level = self._ramp_value(now) if self._tr is not None else (self._v_out_level if self._v_out_level is not None else v_cur)
      # 1. the map says the limit changes ahead: ramp from RAMP_S before the sign to RAMP_S after it
      if ahead_ms > 0 and ahead_dist > 0.0:
        v_new = speed_for_limit(ahead_ms / MPH, self.table) * MPH
        t_sign = now + ahead_dist / max(v_ego, 1.0)
        if abs(v_new - v_cur) > 0.3 and t_sign - now <= RAMP_S:
          if self._tr is not None and self._tr[4] and abs(self._tr[1] - v_new) < 0.3:
            self._tr[2], self._tr[3], self._tr[5] = t_sign - RAMP_S, t_sign + RAMP_S, t_sign   # refine the timing
          elif self._tr is None or now >= self._tr[2]:
            self._tr = [level, v_new, t_sign - RAMP_S, t_sign + RAMP_S, True, t_sign]
      # 2. the limit in force changed
      if prev is not None and self.target_mph != prev:
        if not (self._tr is not None and abs(self._tr[1] - v_cur) < 0.3):   # not the one we were already ramping to
          self._tr = [level, v_cur, now, now + RAMP_S, False, now]
      # 3. ramp finished / warned change never came
      if self._tr is not None and now >= self._tr[3]:
        if abs(self._tr[1] - v_cur) < 0.3:
          self._tr = None
        elif self._tr[4] and now - self._tr[3] > RAMP_HOLD_S:   # we never reached that limit: ramp back
          self._tr = [self._tr[1], v_cur, now, now + RAMP_S, False, now]
      ramping = self._tr is not None
      v_level = self._ramp_value(now + (RAMP_LEAD_S if self._tr[4] else 0.0)) if ramping else v_cur   # lead only when warned
      self._v_out_level = self._ramp_value(now) if ramping else v_cur
    if self.target_mph is None or not long_active:
      self.output_v_target = V_CRUISE_UNSET
    else:
      # ramps are already gradual; the step limit is for anything else (e.g. a limit gone and back)
      self.output_v_target = v_level if self._tr is not None else max(v_level, v_ego - DOWN_STEP_MS)
    self._publish()
    return self.output_v_target

  def _publish(self):
    s = str(self.target_mph) if (self.enabled and self.target_mph is not None) else ""
    if s != self._written:
      try:
        with open(STATE_FILE + ".tmp", "w") as f:
          f.write(s)
        os.replace(STATE_FILE + ".tmp", STATE_FILE)
        self._written = s
      except OSError:
        pass
