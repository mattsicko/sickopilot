"""
LOCAL PATCH (sickopilot, 2026-12-03, v2): highway curve speed with limits learned from demonstrated curves.

Enabled by the `smart_curve` flag file (Matt Menu > Cruise > Smart Curve Speed). Without the flag it runs in shadow mode (logs only).

Why it is split by speed (from drive logs, RAV4 TSS2):
  * Back roads (< ~55 mph): the camera model only sees a tight bend's real sharpness 1-2 s before it, so stock
    SCC-Vision's early/cautious braking is needed. Below HWY_ON this controller hands control back to stock.
  * Highways: curves are gentle and visible far ahead; the car took them at 2.0-2.3 m/s^2 using 60-80% torque, but
    stock braked for anything predicted above 1.3 m/s^2 and cut 2-9 mph more on approach. Here this controller
    replaces stock: it only slows when the curve ahead needs more than the learned limit, ignores one-frame blips,
    and brakes early enough (with a reaction-time margin) to be at the allowed speed when the curve starts.

Learning (per highway speed band, saved to FLAG_DIR/curve_limits.json), from completed curves only:
  * raise slowly, and never above what was demonstrated: a curve tracked well (>= 90% of the requested turn,
    torque < 80%, no driver steering) at a lateral accel above the limit moves the limit a small step toward it;
  * lower fast: torque maxed out, tracking < 85%, or the driver steering in a curve drops the limit at once;
  * always within [LIMIT_FLOOR, LIMIT_CEIL].
"""
import json
import math
import os
import time

import numpy as np

from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.selfdrive.controls.lib.measured_curvature import measured_curvature
from openpilot.selfdrive.car.cruise import V_CRUISE_UNSET

FLAG_DIR = os.getenv("SP_FLAG_DIR", "/data/panda_fw")
FLAG = os.path.join(FLAG_DIR, "smart_curve")      # one toggle: Smart Curve Speed (also map_curve)
STORE = os.path.join(FLAG_DIR, "curve_limits.json")

MPH = 0.44704
HWY_ON, HWY_OFF = 55 * MPH, 52 * MPH     # take over from stock above 55 mph, hand back below 52
BANDS = [(52 * MPH, 65 * MPH), (65 * MPH, 74 * MPH), (74 * MPH, 99.0)]
LIMIT_INIT = 2.3                         # m/s^2, what the logs show the car handles well on highways
LIMIT_FLOOR, LIMIT_CEIL = 1.6, 2.8
HORIZON_T = 7.0                          # s of model prediction
PERSIST_FRAMES = 3                       # a curve must be predicted in 3 consecutive frames (rejects one-frame blips)
PLAN_DECEL = 1.2                         # m/s^2 braking profile toward the curve
REACTION_T = 1.0                         # s margin for planner/actuator lag
RELEASE_MARGIN = 0.5                     # m/s
# the camera model sees curves as gentler the further ahead they are (logs: ~60-80% of the real peak 3-4 s out),
# so predictions are scaled up with look-ahead time
ANTICIPATE_T = [0.0, 2.0, 4.0, 7.0]
ANTICIPATE_K = [1.0, 1.1, 1.25, 1.35]

# curve episode learning
EP_START, EP_MIN_T = 1.5, 1.0            # |desired lat accel| above this for >= 1 s counts as a curve
GOOD_TRACK, GOOD_OUT = 0.90, 0.80
BAD_TRACK, BAD_OUT = 0.85, 0.95
RAISE_STEP, LOWER_STEP = 0.05, 0.2
SAVE_PERIOD = 60.0


def _band(v):
  for i, (lo, hi) in enumerate(BANDS):
    if lo <= v < hi:
      return i
  return None


class _Episode:
  def __init__(self, band):
    self.band = band
    self.n = 0
    self.des, self.act = [], []
    self.max_out = 0.0
    self.sat_n = 0
    self.pressed = False


class CurveSpeedLearned:
  def __init__(self, CP=None):
    self.enabled = False
    self.highway = False
    self.active = False
    self.output_v_target = V_CRUISE_UNSET
    self.output_a_target = 0.0
    self.limit_used = LIMIT_INIT
    self.pred_lat_at_v = 0.0
    self.limits = [LIMIT_INIT] * len(BANDS)
    self._load()
    self._hist: list[float] = []
    self._ep: _Episode | None = None
    self._dirty = False
    self._last_save = time.monotonic()
    self._last_log = 0.0
    self._frame = 0

  # ---------- persistence ----------
  def _load(self):
    try:
      with open(STORE) as f:
        d = json.load(f)
      for i, x in enumerate(d.get("limits", [])[:len(BANDS)]):
        self.limits[i] = float(np.clip(x, LIMIT_FLOOR, LIMIT_CEIL))
    except Exception:
      pass

  def _save(self):
    try:
      tmp = STORE + ".tmp"
      with open(tmp, "w") as f:
        json.dump({"limits": self.limits, "bands_mph": [[round(lo / MPH), round(hi / MPH)] for lo, hi in BANDS],
                   "updated": time.time()}, f)
      os.replace(tmp, STORE)
      self._dirty = False
    except Exception:
      pass

  # ---------- learning from completed curves ----------
  def _learn(self, sm, v_ego):
    try:
      cs = sm['carState']
      ts = sm['controlsState'].lateralControlState.torqueState
      des, act, out = abs(ts.desiredLateralAccel), abs(ts.actualLateralAccel), abs(ts.output)
      lat_active = ts.active
    except Exception:
      return
    band = _band(v_ego)
    in_curve = lat_active and band is not None and des >= EP_START
    if in_curve:
      if self._ep is None:
        self._ep = _Episode(band)
      ep = self._ep
      ep.n += 1
      ep.des.append(des)
      ep.act.append(act)
      ep.max_out = max(ep.max_out, out)
      ep.sat_n += out >= BAD_OUT
      ep.pressed |= bool(cs.steeringPressed)
      return
    if self._ep is not None:
      ep, self._ep = self._ep, None
      if ep.n * 0.05 >= EP_MIN_T:
        self._finish_episode(ep)

  def _finish_episode(self, ep):
    d, a = np.array(ep.des), np.array(ep.act)
    track = float(np.median(a / np.maximum(d, 1e-3)))
    peak = float(np.max(a))
    b, old = ep.band, self.limits[ep.band]
    if ep.pressed or ep.sat_n * 0.05 >= 0.3 or track < BAD_TRACK:
      new = max(LIMIT_FLOOR, min(old - LOWER_STEP, 0.9 * peak if peak < old else old - LOWER_STEP))
      verdict = "lower"
    elif track >= GOOD_TRACK and ep.max_out <= GOOD_OUT and peak > old:
      new = min(LIMIT_CEIL, old + min(RAISE_STEP, peak - old))
      verdict = "raise"
    else:
      new, verdict = old, "keep"
    if new != old:
      self.limits[b] = new
      self._dirty = True
    cloudlog.event("curve_learned_episode", band=b, verdict=verdict, peak=round(peak, 2), track=round(track, 2),
                   max_out=round(ep.max_out, 2), pressed=ep.pressed, old=round(old, 2), new=round(new, 2))

  # ---------- control ----------
  def update(self, sm, long_enabled: bool, long_override: bool, v_ego: float, a_ego: float):
    self._frame += 1
    if self._frame % 20 == 1:
      self.enabled = os.path.exists(FLAG)
    self._learn(sm, v_ego)
    now = time.monotonic()
    if self._dirty and now - self._last_save > SAVE_PERIOD:
      self._last_save = now
      self._save()

    # highway mode with hysteresis; below it the planner keeps stock SCC-Vision
    self.highway = v_ego >= HWY_ON or (self.highway and v_ego >= HWY_OFF)
    b = _band(v_ego)
    limit = self.limits[b] if b is not None else LIMIT_INIT
    self.limit_used = limit

    v_cand = V_CRUISE_UNSET
    self.pred_lat_at_v = 0.0
    try:
      md = sm['modelV2']
      t = np.asarray(md.orientationRate.t)
      sel = t <= HORIZON_T
      yaw = np.abs(np.asarray(md.orientationRate.z)[sel]) * np.interp(t[sel], ANTICIPATE_T, ANTICIPATE_K)
      vx = np.maximum(np.asarray(md.velocity.x)[sel], 1.0)
      d = np.maximum(np.asarray(md.position.x)[sel], 0.0)
      k = yaw / vx
      k_now = measured_curvature(sm, v_ego)   # gyro (steering-angle fallback)
      self.pred_lat_at_v = float(max(np.max(k) if len(k) else 0.0, k_now) * v_ego ** 2)
      if len(k):
        v_allow = np.sqrt(limit / np.maximum(k, 1e-5))
        d_eff = np.maximum(d - v_ego * REACTION_T, 0.0)
        v_now_max = np.sqrt(v_allow ** 2 + 2.0 * PLAN_DECEL * d_eff)
        v_cand = float(min(np.min(v_now_max), math.sqrt(limit / max(k_now, 1e-5))))
    except Exception:
      v_cand = V_CRUISE_UNSET

    self._hist.append(v_cand)
    if len(self._hist) > PERSIST_FRAMES:
      self._hist.pop(0)
    v_target = max(self._hist) if len(self._hist) == PERSIST_FRAMES else V_CRUISE_UNSET

    want = self.highway and long_enabled and not long_override and v_target < V_CRUISE_UNSET
    if want and (v_target < v_ego or (self.active and v_target < v_ego + RELEASE_MARGIN)):
      self.active = True
      self.output_v_target = v_target
      # braking needed to reach the allowed speed in time; never start softer than the car is already braking
      self.output_a_target = float(np.clip(min(a_ego, (v_target - v_ego) / 2.0), -2.0, 0.0))
    else:
      self.active = False
      self.output_v_target = V_CRUISE_UNSET
      self.output_a_target = a_ego

  def overrides_stock(self) -> bool:
    """True when the planner should use this controller's target instead of stock SCC-Vision."""
    return self.enabled and self.highway

  def shadow_log(self, v_ego, v_cruise, stock_active, stock_v_target):
    now = time.monotonic()
    if self.highway and (self.active or stock_active) and now - self._last_log > 0.5:
      self._last_log = now
      cloudlog.event("curve_learned", mode="on" if self.enabled else "shadow", v=round(v_ego, 2),
                     v_cruise=round(v_cruise, 2), learned_active=self.active, learned_v=round(min(self.output_v_target, 99), 2),
                     stock_active=stock_active, stock_v=round(min(stock_v_target, 99), 2), limit=round(self.limit_used, 2),
                     pred_lat=round(self.pred_lat_at_v, 2))
