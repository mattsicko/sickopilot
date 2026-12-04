import sqlite3, zlib, struct, numpy as np, matplotlib
matplotlib.use("Agg"); import matplotlib.pyplot as plt
S = '/data/out'
lat0, lon0 = 42.600926909609065, -73.54846205358297
ML, MO = 110540.0, 111320.0 * np.cos(np.radians(lat0))
xy = lambda la, lo: ((lo - lon0) * MO, (la - lat0) * ML)
db = sqlite3.connect("/data/nav/roads.sqlite")
fig, (ax, ax2) = plt.subplots(1, 2, figsize=(16, 8), gridspec_kw=dict(width_ratios=[1.1, 1]))
TILE = 0.02
for di in (-1, 0, 1):
  for dj in (-1, 0, 1):
    i, j = int((lat0 + 90) / TILE) + di, int((lon0 + 180) / TILE) + dj
    r = db.execute("SELECT d FROM t WHERE k=?", ((i << 16) | j,)).fetchone()
    if not r: continue
    b = zlib.decompress(r[0]); o = 0
    while o < len(b):
      c, n = struct.unpack_from("<BH", b, o); o += 3
      p = np.frombuffer(b, "<i4", 2 * n, o).reshape(n, 2) / 1e6; o += 8 * n
      x, y = xy(p[:, 0], p[:, 1])
      ax.plot(x, y, "-o", color="0.55", lw=6 if c <= 3 else 3, ms=3, alpha=0.6, zorder=1)
d = np.load(f"{S}/curve1.npz")
cols = {"000000b0": "tab:red"}; other = iter(["tab:blue", "tab:green", "tab:purple", "tab:orange"])
labels = set()
for k in d.files:
  a = d[k]; route = k.split("--")[0]
  col = cols.setdefault(route, next(other))
  x, y = xy(a[:, 0], a[:, 1])
  lab = ("drive b0 (the failing test)" if route == "000000b0" else f"drive {route[6:]} (used for memory)")
  ax.plot(x, y, color=col, lw=2.5, label=None if lab in labels else lab, zorder=3); labels.add(lab)
  rr = np.hypot(x, y); sel = rr < 250
  ax2.plot(-np.sign(x[sel]) * rr[sel] if False else x[sel], 1 / np.maximum(a[sel, 2], 1e-4), color=col, lw=2.5)
ax.plot(0, 0, "*", ms=22, color="gold", mec="k", zorder=5, label="tightest point (R 84 m on b0)")
ax.set_xlim(-250, 250); ax.set_ylim(-250, 250); ax.set_aspect("equal"); ax.grid(alpha=0.3)
ax.set_title("b0 curve 1 — 42.60093, -73.54846 (grey = map road lines, dots = map points)")
ax.set_xlabel("metres east"); ax.set_ylabel("metres north"); ax.legend(loc="lower left")
ax2.set_ylim(0, 400); ax2.set_xlim(-250, 250); ax2.grid(alpha=0.3); ax2.axhline(125, ls="--", color="k")
ax2.text(-240, 132, "what the bend memory said (~R125 m)")
ax2.set_title("radius driven on each pass (lower = sharper)"); ax2.set_xlabel("metres east of the tightest point"); ax2.set_ylabel("radius (m)")
plt.tight_layout(); plt.savefig(f"{S}/curve1_map.png", dpi=80)
