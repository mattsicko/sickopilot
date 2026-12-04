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
fd = tempfile.mkdtemp(); os.environ["SP_FLAG_DIR"] = fd; open(os.path.join(fd, "smart_curve"), "w").close()
if os.getenv("SIM_FIRMNESS"):   # Curve Cornering setting 0..4 (Matt's comma: 4 = Firmest); default Normal
  open(os.path.join(fd, "curve_firmness"), "w").write(os.environ["SIM_FIRMNESS"])
import importlib.util as _iu
def _load(name, path):
  sp_ = _iu.spec_from_file_location(name, path); m_ = _iu.module_from_spec(sp_); sp_.loader.exec_module(m_); return m_
ra_mod = _load("road_ahead", os.environ["ROAD_AHEAD_PATH"])
mc_mod = _load("map_curve", os.environ["MAP_CURVE_PATH"])
for _k, _v in os.environ.items():
  if _k.startswith("MC_"):
    setattr(mc_mod, _k[3:], float(_v))
from openpilot.tools.lib.logreader import LogReader  # noqa
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control import vision_controller as vcmod  # noqa
MPH = 2.23694
HWY = 55 / MPH
paths = sorted(sys.argv[2:], key=lambda p: (p.split("/")[-2].rsplit("--", 1)[0], int(p.split("--")[-1].split("/")[0])))

s = 0.0; last_t = None; road = []; models = []; st = {}; gpsl = []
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
    elif w in ("gpsLocationExternal", "gpsLocation"):
      g = getattr(m, w)
      if g.hasFix and g.horizontalAccuracy < 15 and "cs" in st and (not gpsl or t - gpsl[-1][0] >= 0.5):
        gpsl.append((t, g.latitude, g.longitude, g.bearingDeg, s))
    elif w == "carControl":
      st["en"] = m.carControl.longActive
    elif w == "liveMapDataSP":
      st["lim"] = float(m.liveMapDataSP.speedLimit) if m.liveMapDataSP.speedLimitValid else 0.0
    elif w == "controlsState" and "cs" in st:
      road.append((s, m.controlsState.curvature, st["cs"].vEgo, st["cs"].vCruise / 3.6, float(st.get("en", False)),
                   st.get("lim", 0.0)))
    elif w == "modelV2" and "cs" in st:
      md = m.modelV2; tt = np.asarray(md.orientationRate.t)
      k = np.abs(np.asarray(md.orientationRate.z)) / np.maximum(np.asarray(md.velocity.x), 1.0)
      models.append((s, k, tt))
  last_t = None
road = np.array(road, dtype=float); ms = np.array([m[0] for m in models])
RA = ra_mod.RoadAhead(smooth_m=20.0, extra_smooth=(50.0,))
_mc0 = mc_mod.MapCurve(road_ahead=RA, threaded=False)
# road lookups for every GPS fix: split into contiguous chunks, one per core (each chunk keeps its own match history)
def _chunk(part):
  return [(od, _mc0._compute(la, lo, b, od, 0.0)) for (t, la, lo, b, od) in part]
import multiprocessing as _mp
_n = min(os.cpu_count() or 1, max(1, len(gpsl) // 200))
_parts = [gpsl[i * len(gpsl) // _n:(i + 1) * len(gpsl) // _n] for i in range(_n)]
with _mp.get_context("fork").Pool(_n) as _pool:
  fixes = [f for part in _pool.map(_chunk, _parts) for f in part]
fix_odo = np.array([f[0] for f in fixes])
print(f"gps fixes {len(fixes)}, road matched {sum(f[1] is not None for f in fixes)}")


class O:
  def __init__(self, **kw): self.__dict__.update(kw)


class StubMap:
  is_active = False; output_v_target = 255.0; output_a_target = 0.0


trace = (float(os.environ["TRACE_POS"]),) if os.getenv("TRACE_POS") else None
MEM = os.getenv("MEMORY")
MEM_SHIFT = float(os.getenv("MEM_SHIFT", "0"))
MEM_SHARP = float(os.getenv("MEM_SHARP", "1.05"))
MEM_GENTLE = float(os.getenv("MEM_GENTLE", "1.05"))
if MEM is not None:
  # memory profile: |driven curvature| vs distance, smoothed over +-10 m, max-filtered over +-10 m (conservative)
  mem_s = road[:, 0]; _k = np.abs(road[:, 1])
  grid = np.arange(mem_s[0], mem_s[-1], 2.0)
  kg = np.interp(grid, mem_s, _k)
  w = 5
  kg = np.convolve(np.pad(kg, w, mode="edge"), np.ones(2 * w + 1) / (2 * w + 1), mode="valid")
  from numpy.lib.stride_tricks import sliding_window_view
  kg = sliding_window_view(np.pad(kg, w, mode="edge"), 2 * w + 1).max(axis=1)
  mem_s, mem_k = grid, kg
def run(smooth):
  vis = vcmod.SmartCruiseControlVision(); vis.enabled = True; vis._update_params = lambda: None
  mc = mc_mod.MapCurve(road_ahead=RA, threaded=False) if smooth else None
  why = {}
  dt = 0.05; v = road[0, 2]; a = 0.0; pos = road[0, 0]; ir = 0; out = []
  while pos < road[-1, 0] - 1:
    while ir < len(road) - 1 and road[ir + 1, 0] <= pos:
      ir += 1
    _, k_road, v_log, v_cruise, en, lim = road[ir]
    if os.getenv("FORCE_CRUISE_MPH"):   # test: pretend cruise was engaged; set speed = map limit + FORCE_OVER_MPH, else this
      en = 1.0
      v_cruise = (lim + float(os.getenv("FORCE_OVER_MPH", "5")) / MPH) if lim > 5 else float(os.environ["FORCE_CRUISE_MPH"]) / MPH
    j = min(np.searchsorted(ms, pos), len(models) - 1)
    _, k_ahead, t_ahead = models[j]
    vx = np.full(len(k_ahead), max(v, 0.1))
    sm = {"modelV2": O(orientationRate=O(z=k_ahead * vx), velocity=O(x=vx)), "controlsState": O(curvature=k_road)}
    vis.update(sm, bool(en), False, v, a, v_cruise)
    if not en or v_log >= HWY or v >= HWY:
      a_cmd = float(np.clip((v_log - v) / 1.0, -3, 2)); src = "log"
    else:
      v_goal, a_seed = v_cruise, None
      in_charge = False
      if mc is not None:
        fi = np.searchsorted(fix_odo, pos, side="right") - 1
        rd = fixes[fi][1] if fi >= 0 else None
        if rd is not None:
          rd = rd[:7] + (0.0,) + tuple(rd[8:])
        if MEM is not None:   # bend memory: exact driven curvature from an earlier pass (position error MEM_SHIFT m)
          ss = np.arange(0.0, 450.0, 5.0)
          km = np.interp(pos + ss + MEM_SHIFT, mem_s, mem_k)
          rd = (pos, ss, km * MEM_SHARP, km / MEM_GENTLE, 450.0, False, 2.0, 0.0)
        mc.set_road(rd)
        mc._odo = pos - v * 0.05
        t_ahead_s = np.asarray(t_ahead)
        in_charge = mc.update(True, False, v, a, v_cruise, t_ahead_s, k_ahead, abs(k_road), vis.max_pred_lat_acc, now=0.0)
        why[mc.why] = why.get(mc.why, 0) + 1
        why["~recorded"] = why.get("~recorded", 0) + int(mc.recorded)
        if trace is not None and trace[0] - 300 < pos < trace[0] + 40 and int(pos / 10) != getattr(mc, "_tr", -1):
          mc._tr = int(pos / 10)
          rdx = mc._road
          km = float(np.interp(trace[0] - pos, rdx[1] - (mc._odo - rdx[0]), rdx[2])) if rdx is not None else -1
          print(f"TRACE pos-to-curve {trace[0] - pos:5.0f} m  v {v * MPH:4.1f}  a {a:5.2f}  why {mc.why:26s} map k_sharp@curve {km:.4f} (R {1 / max(km, 1e-4):4.0f})  cam k max<=1.5s {k_ahead[np.asarray(t_ahead) <= 1.5].max():.4f}  k_now {abs(k_road):.4f}  stock_pred {vis.max_pred_lat_acc:.2f} with_stock {mc.with_stock} stock_v {min(vis.output_v_target,99) * MPH:4.1f}")
      if os.getenv("TRACE_RANGE") and mc is not None:
        _r0, _r1 = map(float, os.environ["TRACE_RANGE"].split(","))
        if _r0 < pos < _r1 and int(pos / 25) != getattr(mc, "_tr2", -1):
          mc._tr2 = int(pos / 25); rdx = mc._road
          _ss = rdx[1] - (mc._odo - rdx[0]) if rdx is not None else None
          _kn = float(np.interp(0.0, _ss, rdx[2])) if rdx is not None else -1
          _ka = float(np.max(rdx[2][(_ss > 0) & (_ss < 150)])) if rdx is not None and ((_ss > 0) & (_ss < 150)).any() else -1
          print(f"RANGE pos {pos:6.0f}  v {v*MPH:4.1f} cruise {v_cruise*MPH:4.1f} log {v_log*MPH:4.1f}  why {mc.why:12s} act {int(mc.active)} a_out {mc.output_a_target:5.2f}  mem k here {_kn:.4f} (R {1/max(_kn,1e-4):4.0f}) max<150m {_ka:.4f} (R {1/max(_ka,1e-4):4.0f})  k_now {abs(k_road):.4f}  camk<=1.5s {k_ahead[np.asarray(t_ahead) <= 1.5].max():.4f}  rec {int(mc.recorded)}  || {getattr(mc, chr(95)+chr(100)+chr(98)+chr(103), chr(45))}")
      if in_charge and not mc.with_stock:
        a_cmd = mc.output_a_target if mc.active else float(np.clip((v_cruise - v) / 1.5, -2.0, 1.0)); src = "map"
      elif in_charge:   # map + stock both apply: take the stronger braking of the two
        a_map = mc.output_a_target if mc.active else float(np.clip((v_cruise - v) / 1.5, -2.0, 1.0))
        v_goal_s, a_seed_s = v_cruise, None
        if vis.output_v_target < v_goal_s:
          v_goal_s, a_seed_s = vis.output_v_target, vis.output_a_target
        a_st = float(np.clip((v_goal_s - v) / 1.5, -2.0, 1.0))
        if a_seed_s is not None and a_seed_s < 0:
          a_st = min(a_st, a_seed_s)
        a_cmd = min(a_map, a_st); src = "map+stock"
        why["(with stock)"] = why.get("(with stock)", 0) + 1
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
  if mc is not None:
    tot = sum(why.values()); print("map controller time share:", ", ".join(f"{k} {v_ / tot:.0%}" for k, v_ in sorted(why.items(), key=lambda x: -x[1])))
  return np.array(out, dtype=float)


res = {"stock": run(False)}
o = res["stock"]
alat_log = np.abs(o[:, 3]) * o[:, 4] ** 2
mask = (alat_log > 1.3) & (o[:, 5] > 0) & (o[:, 4] < HWY)
idx = np.where(mask)[0]
groups = [g for g in (np.split(idx, np.where(np.diff(idx) > 60)[0] + 1) if len(idx) else []) if len(g) >= 15]
if os.getenv("TRACE_IDX"):
  _g = groups[int(os.environ["TRACE_IDX"])]
  trace = (float(o[_g[np.argmax(alat_log[_g])], 0]),)
res["smooth"] = run(True)


def stats(arr, g):
  pos_pk = o[g[np.argmax(alat_log[g])], 0]
  win = (arr[:, 0] > pos_pk - 250) & (arr[:, 0] < pos_pk + 30)
  w = arr[win]
  if not len(w):
    return None
  alat = np.abs(w[:, 3]) * w[:, 1] ** 2
  if os.getenv("ALAT_WINDOW_S"):   # sustained cornering force: rolling median over a window (ignores steering spikes)
    nwin = max(1, int(float(os.environ["ALAT_WINDOW_S"]) / 0.05))
    pad = np.pad(alat, (nwin // 2, nwin - 1 - nwin // 2), mode="edge")
    alat = np.median(np.lib.stride_tricks.sliding_window_view(pad, nwin), axis=1)
  ipk = np.argmax(alat)
  pre = w[:ipk + 1]
  jerk = np.diff(pre[:, 2]) / 0.05 if len(pre) > 2 else np.array([0.0])
  brk = np.where(pre[:, 2] < -0.3)[0]
  t_before = (pre[-1, 0] - pre[brk[0], 0]) / max(np.mean(pre[:, 1]), 1) if len(brk) else 0.0
  return pre[0, 1] * MPH, w[ipk, 1] * MPH, alat[ipk], pre[:, 2].min(), jerk.min(), t_before


print(f"{'curve':>5} | {'STOCK in->curve mph':>19} {'a_lat':>5} {'brake':>5} {'jerk':>5} {'brk s':>5} | {'MAP    in->curve mph':>20} {'a_lat':>5} {'brake':>5} {'jerk':>5} {'brk s':>5}")
worst = {"stock": 0, "smooth": 0}; over = 0; n = 0; _dv = []; _bs = []; _bm = []; _js = []; _jm = []
for i, g in enumerate(groups):
  a1 = stats(res["stock"], g); a2 = stats(res["smooth"], g)
  if a1 is None or a2 is None:
    continue
  n += 1
  _dv.append(a2[1] - a1[1]); _bs.append(a1[3]); _bm.append(a2[3]); _js.append(a1[4]); _jm.append(a2[4])
  worst["stock"] = max(worst["stock"], a1[2]); worst["smooth"] = max(worst["smooth"], a2[2])
  bad = a2[2] > max(float(mc_mod.a_lat_at(a2[1] / MPH)) + 0.4, a1[2] + 0.1)
  over += bad
  print(f"@{o[g[np.argmax(alat_log[g])], 0]:7.0f}m {i:5d} | {a1[0]:8.0f} -> {a1[1]:5.0f}   {a1[2]:5.2f} {a1[3]:5.2f} {a1[4]:5.1f} {a1[5]:5.1f} | {a2[0]:9.0f} -> {a2[1]:5.0f}   {a2[2]:5.2f} {a2[3]:5.2f} {a2[4]:5.1f} {a2[5]:5.1f}{'   <-- FASTER THAN SAFE' if bad else ''}")
print(f"SUMMARY mean speed at curve vs stock {np.mean(_dv):+.1f} mph; mean peak braking stock {np.mean(_bs):.2f} map {np.mean(_bm):.2f}; mean peak jerk stock {np.mean(_js):.2f} map {np.mean(_jm):.2f}")
print(f"curves {n}; worst lateral accel stock {worst['stock']:.2f} map {worst['smooth']:.2f}; map curves over max(your table+0.4, stock+0.1): {over}")
