"""
LOCAL PATCH (sickopilot, 2026-12-04): curve speed below highway speed from the offline road lines + camera fine-tune.

Why: on back roads the camera only sees a bend's real sharpness 1-2 s ahead, so stock SCC-Vision brakes hard and late
and overshoots low. The road lines (/data/nav/roads.sqlite) show every bend 8+ s ahead; drive logs showed the map is
almost never gentler than the real bend (except turns at junctions) but often sharper (roughly drawn roads).

So for every point of the road ahead the map gives a RANGE of possible sharpness:
  sharp end  = map curvature (tight 20 m smoothing, max with 50 m) * SHARP_MARGIN
  gentle end = map curvature / GENTLE_RATIO        (real bends were up to ~1.9x gentler than the map)
and the car eases toward a target speed in the middle of the matching speed range, but never more than DV_FIX above
the sharp-end speed (what can still be shed gently once the camera sees the bend). Close in (< NEAR_T s) the camera's
measurement decides within the range: gentler -> keep speed / ease back up, sharper -> brake a little more.
Braking builds gradually (jerk limited) and acceleration out of the curve ramps up.

Falls back to stock SCC-Vision (+SCC-Map) whenever: no road match, poor GPS, the path ahead ends at a junction within
the look-ahead (it doesn't know which way you'll go), or the camera clearly sees a curve the map doesn't.
Enabled by FLAG_DIR/map_curve (Matt Menu > Cruise). Highway speeds are left to curve_learned / stock.
"""
import math
import os
import threading
import time

import numpy as np

from openpilot.selfdrive.car.cruise import V_CRUISE_UNSET

FLAG_DIR = os.getenv("SP_FLAG_DIR", "/data/panda_fw")
FLAG = os.path.join(FLAG_DIR, "map_curve")

MPH = 0.44704
V_MIN, V_MAX = 15 * MPH, 55 * MPH        # operating range (above: highway logic)
A_MAP = 1.9                               # m/s^2 lateral target for planned curve speeds
A_CAM = 2.1                               # m/s^2 limit applied to what the camera measures close in
A_NOW = 2.3                               # m/s^2 hard limit on the curvature being driven right now
SHARP_MARGIN = 1.05
GENTLE_RATIO = 1.9
DV_FIX = 1.0                              # m/s (~2 mph) max late correction we plan to leave for the camera
NEAR_T = 1.5                              # s: camera curvature is trusted this close
PLAN_DECEL = 0.8                          # m/s^2 nominal braking profile toward a curve
REACT_T = 0.5
A_MIN, A_OUT = -2.5, 0.6
JERK_IN, JERK_IN_URGENT, JERK_OUT = 0.6, 1.5, 0.5
START_DECEL = 0.6                         # m/s^2 needed before we start acting (no long drawn-out slowdowns)
# camera mid range (NEAR_T..MID_T s): it sees bends gentler the further out they are, so scale it up (as curve_learned)
MID_T = 4.0
ANTICIPATE_T = [0.0, 2.0, 4.0]
ANTICIPATE_K = [1.0, 1.1, 1.25]
CAM_PERSIST = 3                           # frames: ignore one-frame blips
WITH_STOCK_MARGIN = -0.3                  # m/s^2: camera predicts this much more lateral accel than the map -> stock too
EXIT_DECEL = 0.4                          # m/s^2: don't speed up more than could be gently shed before the next bend
SNAP_OK_M, GPS_ACC_OK, FIX_MAX_AGE = 15.0, 15.0, 1.5
DT = 0.05


class MapCurve:
  def __init__(self, road_ahead=None, threaded=True):
    self.enabled = False
    self.active = False           # this controller is setting the curve speed (stock vision replaced)
    self.map_ok = False
    self.output_v_target = V_CRUISE_UNSET
    self.output_a_target = 0.0
    self.a_cmd = 0.0
    self.braking = False
    self.exiting = False
    self.why = "init"
    self._odo = 0.0
    self._road = None             # (odo_at_fix, s, k_sharp, k_gentle, path_len, ended_at_junction, snap_dist, mono_t)
    self.with_stock = False
    self._cam_hist: list[float] = []
    self._frame = 0
    self._ra = road_ahead
    self._threaded = threaded
    self._lock = threading.Lock()
    self._pending = None
    self._evt = threading.Event()
    self._thread = None

  # ---------- road data ----------
  def _road_ahead(self):
    if self._ra is None:
      from openpilot.sunnypilot.selfdrive.controls.lib.road_ahead import RoadAhead
      self._ra = RoadAhead(smooth_m=20.0, extra_smooth=(50.0,))
    return self._ra

  def _compute(self, lat, lon, bearing, odo_fix, t_fix):
    ra = self._road_ahead()
    r = ra.update(lat, lon, bearing)
    if r is None:
      return None
    s, k20 = r
    k50 = ra.k_extra.get(50.0, k20)
    k_sharp = np.maximum(np.abs(k20), np.abs(k50)) * SHARP_MARGIN
    k_gentle = np.abs(k20) / GENTLE_RATIO
    return (odo_fix, s, k_sharp, k_gentle, float(s[-1]), ra.ended_at_junction, ra.snap_dist, t_fix)

  def _worker(self):
    while True:
      self._evt.wait(); self._evt.clear()
      with self._lock:
        job = self._pending; self._pending = None
      if job is None:
        continue
      try:
        res = self._compute(*job)
      except Exception:
        res = None
      with self._lock:
        self._road = res

  def feed_gps(self, lat, lon, bearing, accuracy, has_fix, t_mono):
    """Called with each GPS fix; recomputes the road ahead at ~2 Hz (in a background thread on the car)."""
    if not (self.enabled and has_fix and accuracy < GPS_ACC_OK):
      return
    if self._frame % 10 != 0:   # planner runs at 20 Hz: every 0.5 s
      return
    job = (lat, lon, bearing, self._odo, t_mono)
    if not self._threaded:
      self._road = self._compute(*job)
      return
    if self._thread is None:
      self._thread = threading.Thread(target=self._worker, daemon=True, name="map_curve")
      self._thread.start()
    with self._lock:
      self._pending = job
    self._evt.set()

  def set_road(self, road):
    """Simulation hook: inject a precomputed road-ahead result."""
    self._road = road

  def reset(self, a_ego=0.0):
    self.active = self.braking = self.exiting = False
    self.a_cmd = a_ego
    self.output_v_target = V_CRUISE_UNSET
    self.output_a_target = a_ego

  # ---------- control ----------
  def update(self, long_enabled, long_override, v_ego, a_ego, v_cruise, cam_t, cam_k, k_now, stock_pred_lat=0.0, now=None):
    """cam_t/cam_k: camera-predicted curvature (abs, 1/m) vs time ahead (s); stock_pred_lat: stock SCC-Vision's predicted
    max lateral accel. Returns True if this controller is in charge; self.with_stock=True means stock vision's target
    must still be applied as well (camera sees more curve than the map -> map may be wrong here)."""
    self.with_stock = False
    self._frame += 1
    now = time.monotonic() if now is None else now
    if self._frame % 20 == 1:
      self.enabled = os.path.exists(FLAG)
    self._odo += v_ego * DT

    with self._lock:
      road = self._road
    self.map_ok = False
    if not self.enabled or not long_enabled or long_override or not (V_MIN <= v_ego <= V_MAX):
      self.why = "off" if not self.enabled else "not engaged/override/speed"
      self.reset(a_ego); return False
    if road is None or now - road[7] > FIX_MAX_AGE or road[6] > SNAP_OK_M:
      self.why = "no road match"
      self.reset(a_ego); return False
    odo_fix, s, k_sharp, k_gentle, path_len, ended_junction, _, _ = road
    shift = self._odo - odo_fix
    d = s - shift
    sel = d > -5.0
    d, k_sharp, k_gentle = np.maximum(d[sel], 0.0), k_sharp[sel], k_gentle[sel]
    if len(d) < 4:
      self.why = "path too short"; self.reset(a_ego); return False
    look = v_ego * 8.0
    if ended_junction and path_len - shift < look:
      self.why = "junction ahead"; self.reset(a_ego); return False

    cam_t = np.asarray(cam_t, dtype=float); cam_k = np.asarray(cam_k, dtype=float)
    cam_d = cam_t * v_ego
    # the map is normally the more cautious source; if the camera sees MORE curve ahead than the map does, the map may
    # be wrong here (badly drawn bend, other road): let stock vision brake as well
    horizon = d <= v_ego * 6.0
    map_pred_lat = float(k_sharp[horizon].max() if horizon.any() else 0.0) * v_ego ** 2
    self.with_stock = stock_pred_lat > map_pred_lat + WITH_STOCK_MARGIN
    self.map_ok = True

    # per-point allowed speed from the range
    v_sharp = np.sqrt(A_MAP / np.maximum(k_sharp, 1e-5))
    v_gentle = np.sqrt(A_MAP / np.maximum(k_gentle, 1e-5))
    v_allow = np.minimum(0.5 * (v_sharp + v_gentle), v_sharp + DV_FIX)
    near = d < v_ego * NEAR_T
    if near.any():
      k_cam_at = np.interp(d[near], cam_d, cam_k) if len(cam_d) else np.zeros(near.sum())
      v_cam = np.sqrt(A_MAP / np.maximum(k_cam_at, 1e-5))
      v_allow[near] = np.minimum(v_gentle[near], v_cam)      # camera decides within (or below) the range
    # camera's own near-range points (curves the map may lack) and the curvature being driven now
    cn = cam_t <= NEAR_T
    v_cam_pts = np.sqrt(A_CAM / np.maximum(cam_k[cn], 1e-5)) if cn.any() else np.array([V_CRUISE_UNSET])
    v_now = math.sqrt(A_NOW / max(k_now, 1e-5))
    # camera mid range as a safety net for a map that draws a bend too gently: required decel, blip-filtered
    cm = (cam_t > NEAR_T) & (cam_t <= MID_T)
    a_cam_mid = 0.0
    if cm.any():
      k_mid = cam_k[cm] * np.interp(cam_t[cm], ANTICIPATE_T, ANTICIPATE_K)
      v_mid = np.sqrt(A_CAM / np.maximum(k_mid, 1e-5))
      dm = np.maximum(cam_d[cm] - v_ego * REACT_T, max(v_ego, 1.0))
      a_cam_mid = float(np.min((v_mid ** 2 - v_ego ** 2) / (2.0 * dm)))
    self._cam_hist.append(a_cam_mid)
    if len(self._cam_hist) > CAM_PERSIST:
      self._cam_hist.pop(0)
    a_cam_mid = max(self._cam_hist)       # must persist for CAM_PERSIST frames

    # distance left to slow down; at least 1 s worth, so points already reached ask for (v_allow - v) per second
    # instead of an extreme deceleration
    d_floor = max(v_ego * 1.0, 1.0)
    d_eff = np.maximum(d - v_ego * REACT_T, d_floor)
    a_need_pts = (v_allow ** 2 - v_ego ** 2) / (2.0 * d_eff)
    a_need = float(np.min(a_need_pts))
    if cn.any():
      dc = np.maximum(cam_d[cn] - v_ego * REACT_T, d_floor)
      a_need = min(a_need, float(np.min((v_cam_pts ** 2 - v_ego ** 2) / (2.0 * dc))))
    a_need = min(a_need, a_cam_mid)
    if v_ego > v_now:
      a_need = min(a_need, (v_now - v_ego) / 1.0)
    v_lim_now = float(min(np.min(np.sqrt(v_allow ** 2 + 2 * EXIT_DECEL * d_eff)), v_now, np.min(v_cam_pts)))

    if a_need < -START_DECEL or (self.braking and a_need < 0.0):
      self.braking, self.exiting = True, False
      target_a = max(a_need, A_MIN)
    elif self.braking or self.exiting:
      # past the tightest point: ease back up toward the set speed (hold while the road still limits us)
      self.braking = False
      self.exiting = v_ego < v_cruise - 0.5
      target_a = float(np.clip((min(v_cruise, v_lim_now) - v_ego) / 2.0, 0.0, A_OUT)) if self.exiting else 0.0
    else:
      self.why = "clear road"
      self.reset(a_ego); return True     # map in charge, nothing to do: stock vision stays replaced

    if target_a < self.a_cmd:
      jerk = JERK_IN_URGENT if target_a < self.a_cmd - 0.5 else JERK_IN
      self.a_cmd = max(target_a, self.a_cmd - jerk * DT)
    else:
      self.a_cmd = min(target_a, self.a_cmd + JERK_OUT * DT)
    self.active = True
    self.why = "braking" if self.braking else ("exiting" if self.exiting else "holding")
    self.output_v_target = max(v_ego + self.a_cmd * 1.0, 0.0)
    self.output_a_target = self.a_cmd
    if not self.braking and not self.exiting:
      self.active = False
      self.output_v_target = V_CRUISE_UNSET
    return True
