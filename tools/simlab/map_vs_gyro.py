"""How accurate is the offline map's idea of bends ahead? Compare, along every recorded drive, the bend sharpness the
road-ahead code (same code as the comma) predicts 30-150 m ahead with what the gyro measured when the car got there.
Bend memory disabled so only the map is used. Per lookup: peak map curvature vs peak gyro curvature in the window."""
import glob, os, sys, numpy as np
from multiprocessing import Pool
os.environ["BENDMEM_DB"] = "/nonexistent.sqlite"
sys.path.insert(0, "/opt/sp")
import importlib.util as iu
spec = iu.spec_from_file_location("road_ahead", "/opt/sp/sunnypilot/selfdrive/controls/lib/road_ahead.py")
ra_mod = iu.module_from_spec(spec); spec.loader.exec_module(ra_mod)
CLS = {0: "motorway", 1: "trunk", 2: "primary", 3: "secondary", 4: "tertiary", 5: "local", 6: "ramp"}
WIN = (30.0, 150.0)

def route_rows(segs):
  RA = ra_mod.RoadAhead(smooth_m=20.0, extra_smooth=(50.0,))
  rows = []
  for f in segs:
    d = np.load(f)
    if "lat" not in d.files or len(d["lat"]) < 50: continue
    t, v, k = d["t"], d["v"], d["k"]
    ok = d["ok"].astype(bool) if "ok" in d.files else np.ones(len(t), bool)
    s = np.concatenate([[0], np.cumsum(np.diff(t) * v[1:])])
    # gyro curvature smoothed over ~20 m like the map's tight smoothing
    last = -1e9
    for i in range(len(t)):
      if t[i] - last < 1.0 or v[i] < 6 or d["acc"][i] > 8: continue
      last = t[i]
      r = RA.update(float(d["lat"][i]), float(d["lon"][i]), float(d["hdg"][i]))
      if r is None or not RA.matched: continue
      sa, k20 = r
      k50 = RA.k_extra.get(50.0, k20)
      km = np.maximum(np.abs(k20), np.abs(k50))
      wm = (sa >= WIN[0]) & (sa <= WIN[1])
      if wm.sum() < 3: continue
      wg = (s >= s[i] + WIN[0]) & (s <= s[i] + WIN[1])
      if wg.sum() < 5 or not ok[wg].all(): continue
      if s[wg][-1] - s[i] < WIN[1] - 10: continue     # drive ended / gap
      kg = np.convolve(k[wg], np.ones(3) / 3, mode="same")
      rows.append((float(km[wm].max()), float(kg.max()), RA.road_class if RA.road_class is not None else -1, float(v[i])))
  return rows

if __name__ == "__main__":
  segs = sorted(glob.glob("/data/tracks/*.npz"))
  by_route = {}
  for f in segs:
    by_route.setdefault(os.path.basename(f).rsplit("--", 1)[0], []).append(f)
  for r in by_route:
    by_route[r].sort(key=lambda f: int(f.rsplit("--", 1)[1].split(".")[0]))
  with Pool(os.cpu_count()) as pool:
    res = pool.map(route_rows, list(by_route.values()), chunksize=1)
  a = np.array([x for rr in res for x in rr])
  km, kg, cls, v = a.T
  bend = np.maximum(km, kg) > 1 / 300
  print(f"lookups {len(a)}, with a bend ahead (R<300 m by map or gyro): {bend.sum()}")
  def rep(m, lab):
    if m.sum() < 30: return
    r = km[m] / np.maximum(kg[m], 1e-4)
    print(f"  {lab:24s} n {m.sum():6d}  map/real median {np.median(r):.2f}  middle half {np.percentile(r,25):.2f}-{np.percentile(r,75):.2f}  "
          f"map sharper >30%: {np.mean(r>1.3)*100:4.0f}%  >60%: {np.mean(r>1.6)*100:4.0f}%  map gentler >30%: {np.mean(r<1/1.3)*100:4.0f}%")
  rep(bend, "all roads")
  for c in (0, 1, 2, 3, 4, 5, 6):
    rep(bend & (cls == c), CLS[c])
  for lo, hi, lab in [(1/300, 1/150, "gentle real R150-300"), (1/150, 1/75, "medium real R75-150"), (1/75, 1/20, "sharp real R20-75")]:
    rep(bend & (kg >= lo) & (kg < hi) & (cls >= 2), "back roads " + lab)
  np.save("/data/out/map_vs_gyro.npy", a)
