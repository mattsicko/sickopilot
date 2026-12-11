"""
LOCAL PATCH (sickopilot, 2026-12-04): records the raw inputs of the bend memory while driving, so the comma can learn
new roads by itself after parking (bendlearnd). Fed from plannerd like DriveStats; any error just stops recording.

Appends to TRACK_DIR/live/<route>.{gps,ctl,gyro}.bin (float64 rows, flushed every FLUSH_S; ~3.5 MB per hour):
  gps:  t, lat, lon, bearing_deg, speed, horizontal_accuracy   (fixes only)
  ctl:  t, |controlsState.curvature|, vEgo, steeringPressed    (10 Hz)
  gyro: t, livePose yaw rate                                   (10 Hz)
  steer (2026-12-11, steer_learn): t, |torque output|, saturated, |desired lat accel|, |actual lat accel|, latActive,
         steeringPressed, lane offset (car right of lane centre +, m), lane width, min lane-line prob, yaw rate, vEgo (10 Hz)
t = logMonoTime in seconds (one clock for all of them).
"""
import os
import time

import numpy as np

TRACK_DIR = os.getenv("SP_TRACK_DIR", "/data/sp_tracks")
LIVE_DIR = os.path.join(TRACK_DIR, "live")
FLUSH_S = 5.0
CTL_DT = 0.09                    # s: ~10 Hz (0.1 would drop some 20 Hz samples to jitter)
MIN_FREE_BYTES = 2 * 1024 ** 3   # stop recording below 2 GB free on /data


class TrackRecorder:
  def __init__(self, gps_service, params=None):
    self.gps_service = gps_service
    self.params = params
    self.route = None
    self.started = time.time()
    self.buf = {"gps": [], "ctl": [], "gyro": [], "steer": []}
    self._lane = (0.0, 0.0, 0.0)
    self._last_ctl = 0.0
    self._last_gyro = 0.0
    self._last_flush = time.monotonic()
    os.makedirs(LIVE_DIR, exist_ok=True)
    st = os.statvfs(LIVE_DIR)
    self.enabled = st.f_bavail * st.f_frsize > MIN_FREE_BYTES

  def _route(self):
    if self.route is None and self.params is not None:
      r = self.params.get("CurrentRoute")
      if r:
        self.route = r.decode() if isinstance(r, bytes) else str(r)
    if self.route is None and time.time() - self.started > 60.0:
      self.route = time.strftime("local-%Y%m%d-%H%M%S", time.localtime(self.started))   # loggerd never named it
    return self.route

  def update(self, sm):
    if not self.enabled:
      return
    g = self.gps_service
    if sm.updated[g]:
      m = sm[g]
      if m.hasFix:
        self.buf["gps"].append((sm.logMonoTime[g] * 1e-9, m.latitude, m.longitude, m.bearingDeg, m.speed,
                                m.horizontalAccuracy))
    if sm.updated['livePose']:
      t = sm.logMonoTime['livePose'] * 1e-9
      if t - self._last_gyro >= CTL_DT:
        self._last_gyro = t
        self.buf["gyro"].append((t, sm['livePose'].angularVelocityDevice.z))
    if sm.updated['modelV2']:
      md = sm['modelV2']
      if len(md.laneLines) >= 3 and len(md.laneLines[1].y) and len(md.laneLines[2].y):
        yl, yr = md.laneLines[1].y[0], md.laneLines[2].y[0]
        self._lane = (-(yl + yr) / 2.0, yr - yl, min(md.laneLineProbs[1], md.laneLineProbs[2]))
    if sm.updated['controlsState']:
      t = sm.logMonoTime['controlsState'] * 1e-9
      if t - self._last_ctl >= CTL_DT:
        self._last_ctl = t
        cs = sm['carState']
        self.buf["ctl"].append((t, abs(sm['controlsState'].curvature), cs.vEgo, float(cs.steeringPressed)))
        lcs = sm['controlsState'].lateralControlState
        if lcs.which() == 'torqueState':
          ts = lcs.torqueState
          self.buf["steer"].append((t, abs(ts.output), float(ts.saturated), abs(ts.desiredLateralAccel), abs(ts.actualLateralAccel),
                                    float(sm['carControl'].latActive), float(cs.steeringPressed), *self._lane,
                                    sm['livePose'].angularVelocityDevice.z, cs.vEgo))
    now = time.monotonic()
    if now - self._last_flush > FLUSH_S:
      self._last_flush = now
      self.flush()

  def flush(self):
    route = self._route()
    if route is None:
      return
    for kind, rows in self.buf.items():
      if rows:
        with open(os.path.join(LIVE_DIR, f"{route}.{kind}.bin"), "ab") as f:
          f.write(np.asarray(rows, dtype="<f8").tobytes())
        self.buf[kind] = []


def read_steer(route, live_dir=LIVE_DIR):
  """steer rows of one drive (see header), sorted; empty array if none"""
  p = os.path.join(live_dir, f"{route}.steer.bin")
  a = np.fromfile(p, dtype="<f8") if os.path.exists(p) else np.zeros(0)
  a = a[:len(a) // 12 * 12].reshape(-1, 12)
  return a[np.argsort(a[:, 0], kind="stable")] if len(a) else a


def read_live(route, live_dir=LIVE_DIR):
  """raw files of one drive -> (gps, ctl, gyro) arrays (a torn last row from a power cut is dropped)"""
  out = []
  for kind, ncol in (("gps", 6), ("ctl", 4), ("gyro", 2)):
    p = os.path.join(live_dir, f"{route}.{kind}.bin")
    a = np.fromfile(p, dtype="<f8") if os.path.exists(p) else np.zeros(0)
    a = a[:len(a) // ncol * ncol].reshape(-1, ncol)
    out.append(a[np.argsort(a[:, 0], kind="stable")] if len(a) else a)
  return tuple(out)
