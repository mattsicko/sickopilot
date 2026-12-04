import glob, numpy as np, json
segs = sorted(glob.glob("/data/tracks/000000b0--46f937a367--*.npz"), key=lambda p: int(p.split("--")[-1][:-4]))
L = {k: [] for k in ("lat", "lon", "v", "k", "hdg")}
for p in segs:
  d = dict(np.load(p))
  if "lat" in d:
    for k in L: L[k].append(d[k])
d = {k: np.concatenate(v) for k, v in L.items()}
s = np.concatenate([[0], np.cumsum(d["v"][1:] * 0.1)])
w = (s > 600) & (s < 1200)
i = np.where(w)[0][np.argmax(d["k"][w])]
lat0, lon0 = d["lat"][i], d["lon"][i]
print(json.dumps(dict(lat=float(lat0), lon=float(lon0), s=float(s[i]), R=float(1 / d["k"][i]), v_mph=float(d["v"][i] * 2.237), hdg=float(d["hdg"][i]))))
# every pass (any drive) within 250 m, for plotting
out = {}
for p in glob.glob("/data/tracks/*.npz"):
  t = dict(np.load(p))
  if "lat" not in t: continue
  m = (np.abs(t["lat"] - lat0) < 0.0025) & (np.abs(t["lon"] - lon0) < 0.0033)
  if m.sum() > 5:
    key = p.split("/")[-1][:-4]
    out[key] = np.stack([t["lat"][m], t["lon"][m], t["k"][m], t["v"][m], t["hdg"][m]], 1)
np.savez("/data/out/curve1.npz", **out)
print(len(out), "segments pass here")
