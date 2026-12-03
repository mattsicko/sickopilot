"""
LOCAL PATCH (sickopilot, 2026-12-03): curve speed from the car's own learned steering capability.

Replaces SCC-Vision's fixed 2.0 m/s^2 comfort rule (and its extra "entering" braking) when the
`curve_learned` flag file exists. Without the flag it runs in shadow mode: nothing changes on the road, but
every time it or stock SCC-V would slow down it writes one cloudlog event so the two can be compared.

Capacity (lateral accel the steering can hold at full torque) is learned per speed band from the torque
controller: at high load, capacity ~= actual lateral accel / |normalized steer output|. It starts from torqued's
latAccelFactor and is saved to FLAG_DIR/curve_capacity.json so it carries across drives.

Speed is only reduced when the curve the model predicts ahead (seen in several consecutive frames) needs more than
MARGIN x capacity at the current speed. The target is the fastest speed now that still lets the car brake at
COMFORT_DECEL down to the allowed speed by the time it reaches that part of the curve.
"""
import json
import math
import os
import time

import numpy as np

from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.cruise import V_CRUISE_UNSET

FLAG_DIR = os.getenv("SP_FLAG_DIR", "/data/panda_fw")
FLAG = os.path.join(FLAG_DIR, "curve_learned")
STORE = os.path.join(FLAG_DIR, "curve_capacity.json")

MARGIN = 0.85               # use at most 85% of what the steering can do
COMFORT_DECEL = 1.0         # m/s^2, braking profile toward the curve
HORIZON_T = 7.0             # s of model prediction considered
PERSIST_FRAMES = 4          # model frames (20 Hz) a curve must be seen before acting -> rejects one-frame blips
MIN_V = 9.0                 # m/s (~20 mph); below this curves are left to the driver/model
CAP_MIN, CAP_MAX = 1.2, 4.0
BANDS = [(0, 15), (15, 25), (25, 35), (35, 99)]   # m/s speed bands, learned separately
LEARN_MIN_OUTPUT = 0.45     # only learn from high-load samples (normalized torque)
LEARN_ALPHA = 0.002         # per sample at 100 Hz-equivalent; ~5 s of high load moves the estimate meaningfully
SAVE_PERIOD = 60.0          # s
RELEASE_MARGIN = 0.5        # m/s: stop limiting once target is this far above current speed


def _band(v):
  for i, (lo, hi) in enumerate(BANDS):
    if lo <= v < hi:
      return i
  return len(BANDS) - 1


class CurveSpeedLearned:
  def __init__(self, CP=None):
    self.enabled = False
    self.active = False
    self.output_v_target = V_CRUISE_UNSET
    self.output_a_target = 0.0
    self.cap_used = 0.0
    self.pred_lat_at_v = 0.0          # peak lateral accel ahead if driven at the current speed
    self._laf_default = 2.0
    try:
      self._laf_default = float(CP.lateralTuning.torque.latAccelFactor) or 2.0
    except Exception:
      pass
    self._capacity = [None] * len(BANDS)
    self._load()
    self._hist: list[float] = []       # recent v_target candidates (persistence filter)
    self._last_save = time.monotonic()
    self._dirty = False
    self._frame = 0
    self._last_log = 0.0

  # ---------- persistence ----------
  def _load(self):
    try:
      with open(STORE) as f:
        d = json.load(f)
      caps = d.get("capacity", [])
      for i in range(min(len(caps), len(BANDS))):
        if caps[i] is not None:
          self._capacity[i] = float(np.clip(caps[i], CAP_MIN / MARGIN, CAP_MAX))
    except Exception:
      pass

  def _save(self):
    try:
      tmp = STORE + ".tmp"
      with open(tmp, "w") as f:
        json.dump({"capacity": self._capacity, "bands_ms": BANDS, "updated": time.time()}, f)
      os.replace(tmp, STORE)
      self._dirty = False
    except Exception:
      pass

  # ---------- learning ----------
  def capacity(self, v, laf):
    c = self._capacity[_band(v)]
    return c if c is not None else laf

  def _learn(self, sm, v_ego, laf):
    try:
      cs, ctl = sm['carState'], sm['controlsState']
      ts = ctl.lateralControlState.torqueState
      out, a_act = abs(ts.output), abs(ts.actualLateralAccel)
    except Exception:
      return
    if not ts.active or cs.steeringPressed or v_ego < 8.0 or out < LEARN_MIN_OUTPUT or a_act < 0.5:
      return
    est = float(np.clip(a_act / max(out, 1e-3), CAP_MIN, CAP_MAX))
    b = _band(v_ego)
    cur = self._capacity[b] if self._capacity[b] is not None else laf
    # learn faster downward (car could not keep up) than upward
    alpha = LEARN_ALPHA * (3.0 if est < cur else 1.0)
    self._capacity[b] = cur + (est - cur) * alpha
    self._dirty = True

  # ---------- control ----------
  def update(self, sm, long_enabled: bool, long_override: bool, v_ego: float, a_ego: float):
    self._frame += 1
    self.enabled = os.path.exists(FLAG) if self._frame % 20 == 1 else self.enabled
    laf = self._laf_default
    try:
      ltp = sm['liveTorqueParameters']
      if ltp.liveValid and ltp.latAccelFactorFiltered > 0.5:
        laf = float(ltp.latAccelFactorFiltered)
    except Exception:
      pass

    self._learn(sm, v_ego, laf)
    now = time.monotonic()
    if self._dirty and now - self._last_save > SAVE_PERIOD:
      self._last_save = now
      self._save()

    cap = MARGIN * self.capacity(v_ego, laf)
    self.cap_used = cap

    v_cand = V_CRUISE_UNSET
    self.pred_lat_at_v = 0.0
    try:
      md = sm['modelV2']
      t = np.asarray(md.orientationRate.t)
      sel = t <= HORIZON_T
      yaw = np.abs(np.asarray(md.orientationRate.z)[sel])
      vx = np.maximum(np.asarray(md.velocity.x)[sel], 1.0)
      d = np.maximum(np.asarray(md.position.x)[sel], 0.0)
      k = yaw / vx
      # also the curve we are in right now
      k_now = abs(sm['controlsState'].curvature)
      self.pred_lat_at_v = float(max(np.max(k) if len(k) else 0.0, k_now) * v_ego ** 2)
      if v_ego > MIN_V and len(k):
        v_allow = np.sqrt(cap / np.maximum(k, 1e-5))
        v_now_max = np.sqrt(v_allow ** 2 + 2.0 * COMFORT_DECEL * d)
        v_cand = float(min(np.min(v_now_max), math.sqrt(cap / max(k_now, 1e-5))))
    except Exception:
      v_cand = V_CRUISE_UNSET

    # persistence: act on the least restrictive of the last N frames, so a single-frame spike never brakes
    self._hist.append(v_cand)
    if len(self._hist) > PERSIST_FRAMES:
      self._hist.pop(0)
    v_target = max(self._hist) if len(self._hist) == PERSIST_FRAMES else V_CRUISE_UNSET

    want = long_enabled and not long_override and v_target < V_CRUISE_UNSET
    if want and (v_target < v_ego or (self.active and v_target < v_ego + RELEASE_MARGIN)):
      self.active = True
      self.output_v_target = max(v_target, MIN_V)
      self.output_a_target = min(a_ego, 0.0)   # let the MPC shape the braking; never start it harder than now
    else:
      self.active = False
      self.output_v_target = V_CRUISE_UNSET
      self.output_a_target = a_ego

  def shadow_log(self, v_ego, v_cruise, stock_active, stock_v_target):
    """One rate-limited log line whenever either controller wants to slow down (for post-drive comparison)."""
    now = time.monotonic()
    if (self.active or stock_active) and now - self._last_log > 0.5:
      self._last_log = now
      cloudlog.event("curve_learned", mode="on" if self.enabled else "shadow", v=round(v_ego, 2),
                     v_cruise=round(v_cruise, 2), learned_active=self.active, learned_v=round(min(self.output_v_target, 99), 2),
                     stock_active=stock_active, stock_v=round(min(stock_v_target, 99), 2), cap=round(self.cap_used, 2),
                     pred_lat=round(self.pred_lat_at_v, 2))
