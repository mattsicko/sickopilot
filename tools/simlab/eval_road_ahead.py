"""Evaluate road_ahead.py on logged drives: for every real curve, what did the map predict 4/6/8 s before it?
usage: eval_road_ahead.py <road_ahead.py> <smooth_m,...> <rlogs...>"""
import importlib.util, sys, time
import numpy as np
from openpilot.tools.lib.logreader import LogReader

spec = importlib.util.spec_from_file_location("ra", sys.argv[1]); ra = importlib.util.module_from_spec(spec); spec.loader.exec_module(ra)
smooths = [float(x) for x in sys.argv[2].split(",")]
paths = sorted(sys.argv[3:], key=lambda p: int(p.split("--")[-1].split("/")[0]))
MPH = 2.23694

gps = []; drv = []; st = {}; odo = 0.0; lt = None
for p in paths:
  try:
    lr = LogReader(p, sort_by_time=True)
  except Exception:
    continue
  for m in lr:
    w = m.which(); t = m.logMonoTime * 1e-9
    if w == "carState":
      v = m.carState.vEgo
      if lt is not None and 0 < t - lt < 0.5:
        odo += v * (t - lt)
      lt = t; st["v"] = v
    elif w == "gpsLocationExternal":
      g = m.gpsLocationExternal
      if g.hasFix and g.horizontalAccuracy < 20 and "v" in st and st["v"] > 5 and (not gps or t - gps[-1][0] >= 0.5):
        gps.append((t, g.latitude, g.longitude, g.bearingDeg, odo))
    elif w == "controlsState" and "v" in st:
      drv.append((t, m.controlsState.curvature, st["v"], odo))
  lt = None
gps = np.array(gps); drv = np.array(drv)
a_lat = np.abs(drv[:, 1]) * drv[:, 2] ** 2
idx = np.where((a_lat > 1.3) & (drv[:, 2] > 8))[0]
groups = [g for g in (np.split(idx, np.where(np.diff(idx) > 100)[0] + 1) if len(idx) else []) if len(g) >= 30]
print(f"gps fixes {len(gps)}; curves {len(groups)}")

for sm_m in smooths:
  R = ra.RoadAhead(smooth_m=sm_m)
  t0 = time.monotonic()
  preds = []
  for t, la, lo, b, od in gps:
    r = R.update(la, lo, b)
    preds.append(None if r is None else (od, r[0], np.abs(r[1]), R.snap_dist))
  ms_per = (time.monotonic() - t0) / len(gps) * 1000
  rows = []
  for g in groups:
    j = g[np.argmax(a_lat[g])]
    tp, odp, vp = drv[j, 0], drv[j, 3], drv[j, 2]
    win = np.abs(drv[:, 0] - tp) < 0.75
    k_drv = float(np.median(np.abs(drv[win, 1])))
    out = []
    for lead in (4, 6, 8):
      gi = np.searchsorted(gps[:, 0], tp - lead)
      if gi >= len(gps) or abs(gps[gi, 0] - (tp - lead)) > 1.0 or preds[gi] is None:
        out.append(None); continue
      od, s, k, _sd = preds[gi]
      ahead = odp - od
      sel = np.abs(s - ahead) < 30
      out.append(float(k[sel].max()) if sel.any() else None)
    rows.append((k_drv, vp, out))
  print(f"\n== smoothing {sm_m:.0f} m  ({ms_per:.1f} ms per update)")
  for li, lead in enumerate((4, 6, 8)):
    ratios = np.array([r[2][li] / r[0] for r in rows if r[2][li] is not None])
    miss = sum(r[2][li] is None for r in rows)
    # speed the map would allow vs the speed the real curve allows (same lateral limit): sqrt(k_drv / k_map)
    sp = np.sqrt(1 / np.maximum(ratios, 1e-3))
    gentle = np.sum(sp > 1.10)        # map would allow >10% more speed than the real curve
    gentle_mph = [f"{(s_ - 1) * 100:.0f}%" for s_ in sorted(sp[sp > 1.10])[-5:]]
    print(f"  {lead} s ahead: matched {len(ratios)}/{len(rows)} (no prediction {miss}); map/real sharpness median {np.median(ratios):.2f} "
          f"p10 {np.percentile(ratios, 10):.2f} p90 {np.percentile(ratios, 90):.2f}; map speed vs real: p10 {np.percentile(sp, 10):.2f} "
          f"median {np.median(sp):.2f} p90 {np.percentile(sp, 90):.2f}; map >10% too fast: {gentle} {gentle_mph}")

import os
if os.getenv("DETAIL"):
  R = ra.RoadAhead(smooth_m=smooths[0])
  print("\ncurve  mph  real R  map R(6s)  path ahead m  curve at m  verdict")
  for ci, g in enumerate(groups):
    j = g[np.argmax(a_lat[g])]; tp, odp, vp = drv[j, 0], drv[j, 3], drv[j, 2]
    k_drv = float(np.median(np.abs(drv[np.abs(drv[:, 0] - tp) < 0.75, 1])))
    gi = np.searchsorted(gps[:, 0], tp - 6)
    t, la, lo, b, od = gps[min(gi, len(gps) - 1)]
    r = R.update(la, lo, b)
    if r is None:
      print(f"{ci:5d} {vp*MPH:4.0f} {1/k_drv:7.0f}  no match (snap failed)"); continue
    s_, k_ = r[0], np.abs(r[1]); ahead = odp - od; sel = np.abs(s_ - ahead) < 30
    km = k_[sel].max() if sel.any() else 0
    why = "ok" if km and 0.8 < km / k_drv < 1.3 else ("PATH ENDED before curve (junction)" if s_[-1] < ahead - 30 else ("map gentler" if km < k_drv else "map sharper"))
    print(f"{ci:5d} {vp*MPH:4.0f} {1/k_drv:7.0f} {1/max(km,1e-4):9.0f} {s_[-1]:12.0f} {ahead:10.0f}  {why}")
