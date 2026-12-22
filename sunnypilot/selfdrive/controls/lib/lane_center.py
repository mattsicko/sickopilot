"""
LOCAL PATCH (sickopilot, 2026-12-03): gentle lane-centering pull against slow wander on straights.

Drive logs (RAV4, CD210 model) show the car drifting slowly about +/-15 cm around lane centre (p95 ~0.35 m) with no
fixed offset: the model's planned line meanders. This adds a small curvature bias that nudges the plan toward the
lane centre:  d_kappa = -GAIN * 2 * (centre_y - plan_y) / L^2   (pure-pursuit difference at L = 1.5 s ahead)

Only when it is clearly safe to: both lane lines confident, normal lane width, no lane change, no blinker, no recent
driver steering. Deadband 5 cm, low-pass filtered, faded in/out, and capped, so it can never steer hard. Enabled by
FLAG_DIR/lane_center (Matt Menu > Steering).

2026-12-22 (Matt: "it drifts to one side of the lane, it should stay pretty centred all the time"): 36 drives
(444 engaged min) - no fixed offset (mean +1 cm), wander median 12 cm, but in curves the car was > 30 cm off
centre 16-22% of the time (straights 5%); the longest drifts were narrow (3.0 m) rural lanes at 35-50 mph in
bends, 45-60 cm toward the shoulder, and the model's own plan was just as far off (steering follows the plan
fine; the model chooses the line). v2: works in curves (full up to 1.5 m/s^2 of cornering, none above 2.5) and
from 20 mph, twice the gain, cap 0.25 m/s^2 (was 0.12). Logs cloudlog 'lane_center' once a second.
"""
import os

import numpy as np

from openpilot.common.swaglog import cloudlog

FLAG_DIR = os.getenv("SP_FLAG_DIR", "/data/panda_fw")
FLAG = os.path.join(FLAG_DIR, "lane_center")

DT = 0.01                  # controlsd rate
MIN_V = float(os.getenv("LC_MIN_V", "9.0"))   # m/s (~20 mph; was 15 = 34 mph)
LOOKAHEAD_T, MIN_LOOKAHEAD = 1.5, 20.0
GAIN = float(os.getenv("LC_GAIN", "0.8"))   # was 0.4
DEADBAND = 0.05            # m
MAX_LAT_ACCEL = float(os.getenv("LC_MAX_LAT", "0.25"))   # m/s^2 cap on the correction (was 0.12)
MIN_PROB = 0.7
LANE_W = (2.6, 4.6)        # m
STRAIGHT_LAT_ACCEL = (1.5, 2.5)   # full effect below 1.5 m/s^2 of cornering, none above 2.5 (was 0.4, 0.8: straights only)
FILTER_T = 0.8             # s
FADE_T = 1.0               # s
PRESS_HOLDOFF = 2.0        # s after the driver steers


class LaneCenter:
  def __init__(self):
    self.enabled = False
    self.correction = 0.0      # curvature bias applied (1/m)
    self.error = 0.0           # lane centre minus planned line at the lookahead (m, + = centre to the right)
    self._filt = 0.0
    self._fade = 0.0
    self._press_t = 0.0
    self._frame = 0

  def update(self, model_v2, CS, desired_curvature: float) -> float:
    self._frame += 1
    if self._frame % 100 == 1:
      self.enabled = os.path.exists(FLAG)
    v = CS.vEgo
    self._press_t = PRESS_HOLDOFF if CS.steeringPressed else max(0.0, self._press_t - DT)

    target, ok = 0.0, False
    try:
      probs = model_v2.laneLineProbs
      lane_change = model_v2.meta.laneChangeState != 0
      road_alat = abs(desired_curvature) * v * v
      if (v > MIN_V and probs[1] > MIN_PROB and probs[2] > MIN_PROB and not lane_change and not CS.leftBlinker
          and not CS.rightBlinker and self._press_t == 0.0 and road_alat < STRAIGHT_LAT_ACCEL[1]):
        L = max(MIN_LOOKAHEAD, v * LOOKAHEAD_T)
        l1, l2 = model_v2.laneLines[1], model_v2.laneLines[2]
        yl = float(np.interp(L, l1.x, l1.y))
        yr = float(np.interp(L, l2.x, l2.y))
        width = yr - yl
        if LANE_W[0] <= width <= LANE_W[1]:
          plan_y = float(np.interp(L, model_v2.position.x, model_v2.position.y))
          err = (yl + yr) / 2.0 - plan_y
          self.error = err
          err = np.sign(err) * max(0.0, abs(err) - DEADBAND)
          straight = float(np.interp(road_alat, STRAIGHT_LAT_ACCEL, [1.0, 0.0]))
          cap = MAX_LAT_ACCEL / max(v * v, 1.0)
          # verified on drive logs: model y is to the RIGHT and openpilot curvature is positive to the RIGHT
          # (controlsd negates the vehicle-model curvature). Centre to the right -> positive curvature.
          target = float(np.clip(GAIN * 2.0 * err / (L * L), -cap, cap)) * straight
          ok = True
    except Exception:
      ok = False

    self._fade = min(1.0, self._fade + DT / FADE_T) if ok else max(0.0, self._fade - DT / FADE_T * 2)
    self._filt += (target - self._filt) * (DT / FILTER_T)
    self.correction = self._filt * self._fade
    if self.enabled and self._frame % 100 == 0:
      try:
        cloudlog.event("lane_center", error=round(float(self.error), 3), lat=round(float(self.correction * v * v), 3),
                       active=bool(ok), fade=round(float(self._fade), 2))
      except Exception:
        pass
    return self.correction if self.enabled else 0.0
