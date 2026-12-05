"""parity: harness output vs the model's own logged output (same model that drove), matched by frame id"""
import sys, numpy as np
tag, model = sys.argv[1], sys.argv[2]
a = np.load(f"/data/modelsim/out/{tag}_{model}.npz"); b = np.load(f"/data/modelsim/out/{tag}_LOGGED.npz")
ia = {f: i for i, f in enumerate(a["frame_id"])}
idx = [(ia[f], j) for j, f in enumerate(b["frame_id"]) if f in ia]
A, B = np.array([i for i, _ in idx]), np.array([j for _, j in idx])
A, B = A[30:], B[30:]   # skip warm-up (history buffers filling)
print(f"{len(A)} frames matched")
for k in ("curv", "accel", "path_y10", "path_y20", "path_y40", "plan_v2", "lane_p1", "lane_p2", "lead_p", "lead_x"):
  x, y = a[k][A].astype(float), b[k][B].astype(float)
  c = np.corrcoef(x, y)[0, 1] if x.std() > 1e-6 and y.std() > 1e-6 else float("nan")
  print(f"{k:9s} corr {c:6.3f}  median |diff| {np.median(abs(x - y)):.4f}  p95 {np.percentile(abs(x - y), 95):.4f}  "
        f"logged range {y.min():.3f}..{y.max():.3f}")
