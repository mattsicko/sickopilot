"""Closed-loop back-road sim: stock SCC-Vision vs stock + CurveSmoother, on logged road geometry.

Road = driven curvature vs distance; camera = logged modelV2 frame nearest the simulated position (curvature profile
ahead, re-evaluated at the simulated speed). Stock behaviour: real SmartCruiseControlVision code; planner proxy follows
its target with its a_target seeding (brakes at a_target while it is the limiting source). Smoother: real CurveSmoother.
Speed above 55 mph is left to the logged speed (highway handled elsewhere). Map controller not simulated (no data).
Report: per curve below 55 mph: entry speed, min speed, peak lateral accel, peak braking, peak jerk, and how long
before the curve braking started; for stock and smoother.
usage: sim_back.py <sp-fork root> <rlogs...>"""
import os, sys, tempfile, importlib
import numpy as np

root = sys.argv[1]
sys.path.insert(0, root)
fd = tempfile.mkdtemp(); os.environ["SP_FLAG_DIR"] = fd; open(os.path.join(fd, "curve_smooth"), "w").close()
from openpilot.tools.lib.logreader import LogReader  # noqa
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control import vision_controller as vcmod  # noqa
if os.getenv("CURVE_SMOOTH_PATH"):
  import importlib.util
  _sp = importlib.util.spec_from_file_location("curve_smooth", os.environ["CURVE_SMOOTH_PATH"]); _m = importlib.util.module_from_spec(_sp)
  _sp.loader.exec_module(_m); CurveSmoother = _m.CurveSmoother
else:
  from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.curve_smooth import CurveSmoother  # noqa

MPH = 2.23694
HWY = 55 / MPH
paths = sorted(sys.argv[2:], key=lambda p: (p.split("/")[-2].rsplit("--", 1)[0], int(p.split("--")[-1].split("/")[0])))

s = 0.0; last_t = None; road = []; models = []; st = {}
for p in paths:
  try:
    lr = LogReader(p, sort_by_time=True)
  except Exception:
    continue
  for m in lr:
    w = m.which(); t = m.logMonoTime * 1e-9
    if w == "carState":
      cs = m.carState
      if last_t is not None and 0 < t - last_t < 0.5:
        s += cs.vEgo * (t - last_t)
      last_t = t; st["cs"] = cs
    elif w == "carControl":
      st["en"] = m.carControl.longActive
    elif w == "controlsState" and "cs" in st:
      road.append((s, m.controlsState.curvature, st["cs"].vEgo, st["cs"].vCruise / 3.6, float(st.get("en", False))))
    elif w == "modelV2" and "cs" in st:
      md = m.modelV2; tt = np.asarray(md.orientationRate.t)
      k = np.abs(np.asarray(md.orientationRate.z)) / np.maximum(np.asarray(md.velocity.x), 1.0)
      models.append((s, k, tt))
  last_t = None
road = np.array(road, dtype=float); ms = np.array([m[0] for m in models])


class O:
  def __init__(self, **kw): self.__dict__.update(kw)


class StubMap:
  is_active = False; output_v_target = 255.0; output_a_target = 0.0


def run(smooth):
  vis = vcmod.SmartCruiseControlVision(); vis.enabled = True; vis._update_params = lambda: None
  sm_ctrl = CurveSmoother() if smooth else None
  dt = 0.05; v = road[0, 2]; a = 0.0; pos = road[0, 0]; ir = 0; out = []
  while pos < road[-1, 0] - 1:
    while ir < len(road) - 1 and road[ir + 1, 0] <= pos:
      ir += 1
    _, k_road, v_log, v_cruise, en = road[ir]
    j = min(np.searchsorted(ms, pos), len(models) - 1)
    _, k_ahead, t_ahead = models[j]
    vx = np.full(len(k_ahead), max(v, 0.1))
    sm = {"modelV2": O(orientationRate=O(z=k_ahead * vx), velocity=O(x=vx)), "controlsState": O(curvature=k_road)}
    vis.update(sm, bool(en), False, v, a, v_cruise)
    if not en or v_log >= HWY or v >= HWY:
      a_cmd = float(np.clip((v_log - v) / 1.0, -3, 2)); src = "log"
    else:
      v_goal, a_seed = v_cruise, None
      if sm_ctrl is not None:
        sm_ctrl.update(vis, StubMap(), True, False, v, a, v_cruise, False)
      if sm_ctrl is not None and sm_ctrl.active:
        a_cmd = sm_ctrl.output_a_target; src = "smooth"
      else:
        if vis.output_v_target < v_goal:
          v_goal, a_seed = vis.output_v_target, vis.output_a_target
        a_cmd = float(np.clip((v_goal - v) / 1.5, -2.0, 1.0))
        if a_seed is not None:
          a_cmd = min(a_cmd, a_seed) if a_seed < 0 else a_cmd
        src = "stock"
    a += (a_cmd - a) * (dt / 0.6)
    v = max(0.0, v + a * dt)
    if v < 1.0 and v_log < 1.0:
      k2 = ir + 1
      while k2 < len(road) - 1 and road[k2, 2] < 1.0:
        k2 += 1
      pos = max(pos + 0.05, road[k2, 0]); v = road[k2, 2]; a = 0.0
      continue
    pos += max(v, 0.2) * dt
    out.append((pos, v, a, k_road, v_log, en))
  return np.array(out, dtype=float)


res = {"stock": run(False), "smooth": run(True)}
o = res["stock"]
alat_log = np.abs(o[:, 3]) * o[:, 4] ** 2
mask = (alat_log > 1.3) & (o[:, 5] > 0) & (o[:, 4] < HWY)
idx = np.where(mask)[0]
groups = [g for g in (np.split(idx, np.where(np.diff(idx) > 60)[0] + 1) if len(idx) else []) if len(g) >= 15]


def stats(arr, g):
  pos_pk = o[g[np.argmax(alat_log[g])], 0]
  win = (arr[:, 0] > pos_pk - 250) & (arr[:, 0] < pos_pk + 30)
  w = arr[win]
  if not len(w):
    return None
  alat = np.abs(w[:, 3]) * w[:, 1] ** 2
  ipk = np.argmax(alat)
  pre = w[:ipk + 1]
  jerk = np.diff(pre[:, 2]) / 0.05 if len(pre) > 2 else np.array([0.0])
  brk = np.where(pre[:, 2] < -0.3)[0]
  t_before = (pre[-1, 0] - pre[brk[0], 0]) / max(np.mean(pre[:, 1]), 1) if len(brk) else 0.0
  return pre[0, 1] * MPH, w[ipk, 1] * MPH, alat[ipk], pre[:, 2].min(), jerk.min(), t_before


print(f"{'curve':>5} | {'STOCK in->curve mph':>19} {'a_lat':>5} {'brake':>5} {'jerk':>5} {'brk s':>5} | {'SMOOTH in->curve mph':>20} {'a_lat':>5} {'brake':>5} {'jerk':>5} {'brk s':>5}")
worst = {"stock": 0, "smooth": 0}; over = 0; n = 0
for i, g in enumerate(groups):
  a1 = stats(res["stock"], g); a2 = stats(res["smooth"], g)
  if a1 is None or a2 is None:
    continue
  n += 1
  worst["stock"] = max(worst["stock"], a1[2]); worst["smooth"] = max(worst["smooth"], a2[2])
  bad = a2[2] > max(2.2, a1[2] + 0.1)
  over += bad
  print(f"{i:5d} | {a1[0]:8.0f} -> {a1[1]:5.0f}   {a1[2]:5.2f} {a1[3]:5.2f} {a1[4]:5.1f} {a1[5]:5.1f} | {a2[0]:9.0f} -> {a2[1]:5.0f}   {a2[2]:5.2f} {a2[3]:5.2f} {a2[4]:5.1f} {a2[5]:5.1f}{'   <-- FASTER THAN SAFE' if bad else ''}")
print(f"curves {n}; worst lateral accel stock {worst['stock']:.2f} smooth {worst['smooth']:.2f}; smooth curves over max(2.2, stock+0.1): {over}")
