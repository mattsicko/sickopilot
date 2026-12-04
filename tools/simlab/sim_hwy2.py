"""Closed-loop speed simulation of curve_learned v2 over a logged drive.

Road geometry = actual driven curvature (controlsState.curvature) vs distance travelled. Camera prediction = the
logged modelV2 frame nearest to the simulated position (its curvature profile ahead, re-indexed by distance).
Speed dynamics: target speed from the controller (new) above 52 mph; below that stock is in charge, approximated by
never being faster than the logged speed at that position. Accel limited to [-2.0, +1.0] m/s^2 with 0.6 s lag.
Without any curve limit the sim speed follows the logged set speed.

Reports every curve (driven |lat accel| > 1.2 m/s^2 either logged or simulated): logged speed and lateral accel
(what stock did) vs simulated speed and lateral accel (what the new controller would have done).
usage: sim_hwy.py <curve_learned.py> <rlogs...>
"""
import importlib.util
import os
import sys
import tempfile

import numpy as np

fd = tempfile.mkdtemp(); os.environ["SP_FLAG_DIR"] = fd; open(os.path.join(fd, "smart_curve"), "w").close()
spec = importlib.util.spec_from_file_location("cl", sys.argv[1]); cl = importlib.util.module_from_spec(spec); spec.loader.exec_module(cl)
open(os.path.join(fd, "smart_curve"), "w").close()
def _load(name, path):
  sp_ = importlib.util.spec_from_file_location(name, path); m_ = importlib.util.module_from_spec(sp_); sp_.loader.exec_module(m_); return m_
ra_mod = _load("road_ahead", os.environ["ROAD_AHEAD_PATH"]); mc_mod = _load("map_curve", os.environ["MAP_CURVE_PATH"])
USE_MAP = os.getenv("USE_MAP") == "1"
from openpilot.tools.lib.logreader import LogReader  # noqa: E402

MPH = 2.23694
paths = sorted(sys.argv[2:], key=lambda p: int(p.split("--")[-1].split("/")[0]))

# ---- collect the drive on a distance axis ----
s = 0.0; last_t = None; gpsl = []
road = []      # (s, curvature, v_log, v_cruise, engaged, seg)
models = []    # (s, k_ahead[], d_ahead[])
st = {}
for p in paths:
  seg = p.split("--")[-1].split("/")[0]
  try:
    lr = LogReader(p, sort_by_time=True)
  except Exception:
    continue
  for m in lr:
    w = m.which()
    t = m.logMonoTime * 1e-9
    if w == "carState":
      cs = m.carState
      if last_t is not None and 0 < t - last_t < 0.5:
        s += cs.vEgo * (t - last_t)
      last_t = t
      st["cs"] = cs
    elif w == "carControl":
      st["en"] = m.carControl.enabled
    elif w == "gpsLocationExternal":
      g = m.gpsLocationExternal
      if g.hasFix and g.horizontalAccuracy < 15 and "cs" in st and (not gpsl or t - gpsl[-1][0] >= 0.5):
        gpsl.append((t, g.latitude, g.longitude, g.bearingDeg, s))
    elif w == "controlsState" and "cs" in st:
      road.append((s, m.controlsState.curvature, st["cs"].vEgo, st["cs"].vCruise / 3.6, st.get("en", False), seg))
    elif w == "modelV2" and "cs" in st:
      md = m.modelV2
      tt = np.asarray(md.orientationRate.t); sel = tt <= cl.HORIZON_T
      k = np.abs(np.asarray(md.orientationRate.z)[sel]) / np.maximum(np.asarray(md.velocity.x)[sel], 1.0)
      d = np.maximum(np.asarray(md.position.x)[sel], 0.0)
      models.append((s, k, d, tt[sel]))
road = np.array([r[:5] for r in road], dtype=float); segs = [r[5] for r in []]
segnames = []
ms = np.array([m[0] for m in models])
RA = ra_mod.RoadAhead(smooth_m=20.0, extra_smooth=(50.0, mc_mod.HWY_SMOOTH_M))
_mc0 = mc_mod.MapCurve(road_ahead=RA, threaded=False)
fixes = []; fix_cls = []
for (t, la, lo, b, od) in gpsl:
  fixes.append((od, _mc0._compute(la, lo, b, od, 0.0))); fix_cls.append((RA.road_class, la, lo))
fix_odo = np.array([f[0] for f in fixes])
print(f"gps fixes {len(fixes)}, road matched {sum(f[1] is not None for f in fixes)}, with memory {sum(1 for f in fixes if f[1] is not None and f[1][8].any())}")
mc = mc_mod.MapCurve(road_ahead=RA, threaded=False)
map_slow = 0.0; slow_ev = []
print(f"drive {road[-1, 0] / 1609:.1f} mi")


class FakeSM(dict):
  pass


class Obj:
  def __init__(self, **kw):
    self.__dict__.update(kw)


ctrl = cl.CurveSpeedLearned(None)
ctrl.enabled = True
dt = 0.05
v = road[0, 2]; a = 0.0; pos = road[0, 0]
out = []   # (s, v_sim, k_road, v_log, engaged)
i_road = 0
while pos < road[-1, 0] - 1:
  while i_road < len(road) - 1 and road[i_road + 1, 0] <= pos:
    i_road += 1
  _, k_road, v_log, v_cruise, en = road[i_road]
  j = min(np.searchsorted(ms, pos), len(models) - 1)
  _, k_ahead, d_ahead, t_ahead = models[j]
  # emulate the inputs the controller reads
  md = Obj(orientationRate=Obj(t=np.linspace(0, cl.HORIZON_T, len(k_ahead)), z=k_ahead * np.maximum(v, 1.0)),
           velocity=Obj(x=np.full(len(k_ahead), max(v, 1.0))), position=Obj(x=d_ahead))
  sm = FakeSM(modelV2=md, controlsState=Obj(curvature=k_road, lateralControlState=Obj(torqueState=Obj(
    desiredLateralAccel=k_road * v * v, actualLateralAccel=k_road * v * v, output=0.5, active=False))),
    carState=Obj(steeringPressed=False))
  ctrl.update(sm, bool(en), False, v, a)
  mc_v = 255.0
  if USE_MAP and en:
    fi = np.searchsorted(fix_odo, pos, side="right") - 1
    rd = fixes[fi][1] if fi >= 0 else None
    if rd is not None:
      rd = rd[:7] + (0.0,) + tuple(rd[8:])
    mc.set_road(rd); mc._odo = pos - v * 0.05
    hw = ctrl.highway
    k_ah = k_ahead
    inc = mc.update(True, False, v, a, v_cruise if v_cruise > 0 else v_log, np.asarray(t_ahead), k_ah, abs(k_road), 0.0, now=0.0,
                    a_lat_limit=ctrl.limit_used if hw else None)
    if inc and mc.active:
      mc_v = mc.output_v_target
  if not en:
    v_goal = v_log
  else:
    v_goal = v_cruise if v_cruise > 0 else v_log
    if ctrl.highway and ctrl.active:
      v_goal = min(v_goal, ctrl.output_v_target)
    if ctrl.highway and mc_v < v_goal:
      v_goal = mc_v; map_slow += 0.05
      slow_ev.append((pos, v, mc_v, fix_cls[fi][0] if fi >= 0 and fix_cls[fi][0] is not None else -1, mc.recorded, v_log))
    if not ctrl.highway:
      v_goal = min(v_goal, v_log)   # stock in charge below 52 mph: at most as fast as it really went
  a_cmd = float(np.clip((v_goal - v) / 1.5, -2.0, 1.0))
  a += (a_cmd - a) * (dt / 0.6)
  v = max(0.0, v + a * dt)
  if v < 1.0 and v_log < 1.0:   # stopped in the log too: skip ahead to where the car moved again
    nxt = np.searchsorted(road[:, 2] > 1.0, True, sorter=None) if False else None
    k2 = i_road + 1
    while k2 < len(road) - 1 and road[k2, 2] < 1.0:
      k2 += 1
    pos = max(pos + 0.05, road[k2, 0]); v = road[k2, 2]; a = 0.0
    continue
  pos += max(v, 0.2) * dt
  out.append((pos, v, k_road, v_log, en))

o = np.array(out, dtype=float)
alat_sim = np.abs(o[:, 2]) * o[:, 1] ** 2
alat_log = np.abs(o[:, 2]) * o[:, 3] ** 2
# curves: contiguous stretches where either lat accel > 1.2 and engaged
mask = ((alat_sim > 1.2) | (alat_log > 1.2)) & (o[:, 4] > 0)
print(f"{'mile':>5} {'logged mph':>10} {'logged a_lat':>12} {'sim mph':>8} {'sim a_lat':>9}")
idx = np.where(mask)[0]
groups = np.split(idx, np.where(np.diff(idx) > 40)[0] + 1) if len(idx) else []
worst = 0.0; over = 0
for g in groups:
  if len(g) < 20:
    continue
  ks = g[np.argmax(alat_sim[g])]
  kl = g[np.argmax(alat_log[g])]
  worst = max(worst, alat_sim[ks])
  over += alat_sim[ks] > 2.5
  flag = "  <-- over 2.5" if alat_sim[ks] > 2.5 else ""
  print(f"{o[g[0], 0] / 1609:5.1f} {o[kl, 3] * MPH:10.0f} {alat_log[kl]:12.2f} {o[ks, 1] * MPH:8.0f} {alat_sim[ks]:9.2f}{flag}")
print(f"curves {len([g for g in groups if len(g) >= 20])}; worst simulated lateral accel {worst:.2f} m/s^2; curves over 2.5: {over}; "
      f"time the map/memory set a lower speed than the highway system: {map_slow:.0f} s")

if slow_ev:
  ev = np.array([(e[0], e[1], e[2], -1 if e[3] is None else e[3], e[4], e[5]) for e in slow_ev], dtype=float)
  br = np.where(np.diff(ev[:, 0]) > 200)[0] + 1
  print("map-caused slowdowns (mile, length s, speed, map target, road class, recorded, logged speed):")
  for g in np.split(np.arange(len(ev)), br):
    e = ev[g]
    print(f"  mile {e[0,0]/1609:5.1f}  {len(g)*0.05:5.1f} s  v {e[:,1].mean()*MPH:3.0f}  target {e[:,2].min()*MPH:3.0f}  class {int(np.median(e[:,3]))}  recorded {e[:,4].mean():.0%}  logged {e[:,5].mean()*MPH:3.0f} mph")
