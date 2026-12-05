import sys, numpy as np
d = np.load(sys.argv[1]); tr = np.load(sys.argv[2])
yawv = np.interp(d["t"], tr["t"], tr["yaw"]) * np.interp(d["t"], tr["t"], tr["v"])
conf = np.minimum(d["lane_p1"], d["lane_p2"]) > 0.5
for x in (10, 20, 30):
  c = (d[f"ll{x}"] + d[f"lr{x}"]) / 2; dev = (d[f"pth{x}"] - c) * 100; w = d[f"lr{x}"] - d[f"ll{x}"]
  for lab, m in (("straight", (abs(yawv) < 0.3) & conf), ("left bend", (yawv >= 1) & conf), ("right bend", (yawv <= -1) & conf)):
    if m.sum() > 10:
      print(f"{x} m {lab:10s} n {m.sum():4d} path-centre {np.mean(dev[m]):+5.0f} cm (|.| {np.mean(abs(dev[m])):3.0f})  "
            f"width {np.median(w[m]):.2f}  ll {np.median(d[f'll{x}'][m]):+.2f} lr {np.median(d[f'lr{x}'][m]):+.2f} pth {np.median(d[f'pth{x}'][m]):+.2f}")
