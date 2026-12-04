# how hard does the driver corner at each speed? peak lateral accel per curve, binned by speed at the peak
import glob, numpy as np
from multiprocessing import Pool
MPH = 0.44704
def peaks(p):
  d = dict(np.load(p))
  if "lat" not in d or len(d["v"]) < 50: return []
  v, k, pr = d["v"], d["k"], d["pressed"]
  a = v * v * k
  out = []; i = 0; n = len(a)
  inc = (k > 1 / 1500) & (v > 4)
  while i < n:
    if inc[i]:
      j = i
      while j < n and inc[j]: j += 1
      if j - i >= 15:                         # >= 1.5 s of curve
        m = i + int(np.argmax(a[i:j]))
        # sustained peak: 1 s median around the max, ignores spikes
        lo, hi = max(i, m - 5), min(j, m + 5)
        v_before = float(np.max(v[max(0, i - 80):i + 1]))       # speed in the 8 s before the bend
        if v_before - float(np.min(v[i:j])) >= 3 * MPH:        # only bends you slowed down for
          out.append((float(np.min(v[i:j])), float(np.median(a[lo:hi])), float(pr[i:j].mean())))
      i = j
    else:
      i += 1
  return out
with Pool(16) as pool:
  res = [x for r in pool.map(peaks, sorted(glob.glob("/data/tracks/*.npz"))) for x in r]
r = np.array(res)
print(f"curves found: {len(r)}")
print(" speed band   curves   typical(median)  firm(85th pct)  max")
for lo in range(10, 85, 5):
  s = (r[:, 0] >= lo * MPH) & (r[:, 0] < (lo + 5) * MPH)
  if s.sum() >= 8:
    a = r[s, 1]
    print(f"  {lo:2d}-{lo+5:2d} mph  {s.sum():6d}   {np.median(a):5.2f}           {np.percentile(a, 85):5.2f}          {a.max():5.2f}")
