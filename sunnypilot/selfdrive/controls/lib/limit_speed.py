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

  def _reload(self, now):
    if now - self._last_read > 2.0:
      self._last_read = now
      self.enabled = os.path.exists(FLAG)
      self.table = read_table()

  def update(self, limit_ms: float, v_ego: float, long_active: bool, now: float) -> float:
    self._reload(now)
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
    if self.target_mph is None or not long_active:
      self.output_v_target = V_CRUISE_UNSET
    else:
      v_t = self.target_mph * MPH
      self.output_v_target = max(v_t, v_ego - DOWN_STEP_MS)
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
