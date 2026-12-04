import glob, numpy as np, math
from openpilot.sunnypilot.selfdrive.controls.lib.road_ahead import RoadAhead
route = "000000af--13d4e6ed1a"
segs = sorted(glob.glob(f"/data/tracks/{route}--*.npz"), key=lambda p: int(p.split("--")[-1][:-4]))
T = {k: [] for k in ("t", "lat", "lon", "v", "k", "hdg")}
for p in segs:
  d = dict(np.load(p))
  if "lat" in d:
    for k in T: T[k].append(d[k])
d = {k: np.concatenate(v) for k, v in T.items()}
s = np.concatenate([[0], np.cumsum(np.clip(np.diff(d["t"]), 0, 0.5) * d["v"][1:])]) / 1609.34
ra = RoadAhead(smooth_m=20.0, extra_smooth=(50.0, 200.0))
last = -1
for i in np.where((s > 85.0) & (s < 85.75))[0]:
  if s[i] - last < 0.04: continue
  last = s[i]
  r = ra.update(d["lat"][i], d["lon"][i], d["hdg"][i])
  if r is None:
    print(f"mile {s[i]:.2f}: no road"); continue
  S, k = r; km = ra.k_mem; kh = np.abs(ra.k_extra[200.0])
  j = int(np.nanargmax(km)) if km is not None and np.isfinite(km).any() else None
  # what you actually drove over the same distance ahead
  ahead = (s >= s[i]) & (s <= s[i] + S[-1] / 1609.34)
  print(f"mile {s[i]:.2f} class {ra.road_class}: map R(200m) min {1/max(kh.max(),1e-5):6.0f} m | memory R min "
        f"{(1/km[j]) if j is not None else float('nan'):6.0f} m at {S[j] if j is not None else 0:4.0f} m ahead "
        f"(memory covers {np.mean(np.isfinite(km)) if km is not None else 0:.0%}) | you drove R min {1/max(d['k'][ahead].max(),1e-5):6.0f} m"
        + (f" | memory pt {ra._local[0] + 0:.5f}" if False else ""))
  if j is not None and 1 / km[j] < 600:
    lat0, lon0, _ = ra._local
print("done")
