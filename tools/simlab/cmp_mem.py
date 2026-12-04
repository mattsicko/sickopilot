import sqlite3, zlib, struct, glob, numpy as np
def load(p):
  out = {}
  for k, d in sqlite3.connect(p).execute("select k, d from t"):
    b = zlib.decompress(d)
    for i in range(0, len(b), 12):
      la, lo, h, kk, n = struct.unpack_from("<iiBHB", b, i)
      out[(la, lo, h)] = kk / 1e5
  return out
a = load("/data/out/bendmem.v1.sqlite"); b = load("/data/out_v2/bendmem.sqlite")
common = [c for c in a if c in b]
ka = np.array([a[c] for c in common]); kb = np.array([b[c] for c in common])
print(f"cells old {len(a)}, new {len(b)}, shared {len(common)}")
for lo, hi, lab in [(1/400, 1/200, "gentle R200-400"), (1/200, 1/100, "medium R100-200"), (1/100, 1/30, "sharp R30-100")]:
  m = (ka >= lo) & (ka < hi)
  r = kb[m] / ka[m]
  print(f"  {lab}: n {m.sum():6d}  new/old median {np.median(r):.3f}  middle half {np.percentile(r,25):.3f}-{np.percentile(r,75):.3f}  "
        f"cells changed >10%: {np.mean(abs(r-1)>0.10)*100:.0f}%")
# sample sources
tot = gy = bad = 0
for f in glob.glob("/data/tracks/*.npz"):
  d = np.load(f)
  if "ok" not in d.files: continue
  sel = d["v"] > 5
  tot += sel.sum(); gy += np.isfinite(d["k_gyro"][sel]).sum(); bad += (~d["ok"][sel].astype(bool)).sum()
print(f"samples {tot}: from gyro {gy/tot*100:.1f}%, steering fallback {100-gy/tot*100:.1f}%, dropped by cross-checks {bad/tot*100:.2f}%")
