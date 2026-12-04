"""compare bend sharpness from steering angle, gyro yaw rate, GPS heading, at real corners"""
import glob, os, sys, numpy as np
from multiprocessing import Pool
from openpilot.tools.lib.logreader import LogReader
def one(p):
  st, ctl, gyro, gps = {}, [], [], []
  try:
    for m in LogReader(p, sort_by_time=True):
      w = m.which(); t = m.logMonoTime * 1e-9
      if w == "carState": st["v"] = m.carState.vEgo
      elif w == "controlsState" and "v" in st: ctl.append((t, m.controlsState.curvature, st["v"]))
      elif w == "livePose": gyro.append((t, m.livePose.angularVelocityDevice.z))
      elif w == "gpsLocationExternal" and m.gpsLocationExternal.hasFix:
        g = m.gpsLocationExternal; gps.append((t, g.bearingDeg, g.speed, g.horizontalAccuracy))
  except Exception:
    return None
  if len(ctl) < 100 or len(gyro) < 100 or len(gps) < 50: return None
  c = np.array(ctl); y = np.array(gyro); g = np.array(gps)
  t = c[:, 0]; v = c[:, 2]
  k_steer = c[:, 1]
  yaw = np.interp(t, y[:, 0], y[:, 1])
  k_gyro = yaw / np.maximum(v, 1)
  hd = np.unwrap(np.radians(g[:, 1])); s = np.concatenate([[0], np.cumsum(np.diff(g[:, 0]) * g[1:, 2])])
  # GPS: heading change over +-15 m of travel
  s_t = np.interp(t, g[:, 0], s); hd_t = np.interp(t, g[:, 0], hd)
  k_gps = np.full_like(t, np.nan)
  for i in range(0, len(t), 5):
    a = np.interp(s_t[i] - 15, s_t, hd_t); b = np.interp(s_t[i] + 15, s_t, hd_t)
    k_gps[i] = (b - a) / 30.0
  acc = np.interp(t, g[:, 0], g[:, 3])
  sel = (v > 8) & (np.abs(k_gyro) > 1 / 400) & (acc < 5) & np.isfinite(k_gps)
  if sel.sum() < 20: return None
  return np.stack([k_steer[sel], k_gyro[sel], k_gps[sel], v[sel]], 1)
if __name__ == "__main__":
  segs = sorted(glob.glob("/data/logs/*/rlog.zst"))[::6]
  with Pool(os.cpu_count()) as pool:
    res = [r for r in pool.map(one, segs, chunksize=2) if r is not None]
  d = np.concatenate(res)
  ks, kg, kp, v = np.abs(d[:, 0]), np.abs(d[:, 1]), np.abs(d[:, 2]), d[:, 3]
  print(f"{len(res)} segments, {len(d)} samples in bends (radius < 400 m)")
  # sign convention check
  print("sign agreement steer vs gyro:", np.mean(np.sign(d[:, 0]) == np.sign(d[:, 1])).round(3), " gyro vs gps:", np.mean(np.sign(d[:, 1]) == np.sign(d[:, 2])).round(3))
  for lo, hi, lab in [(1/400, 1/200, "gentle R200-400 m"), (1/200, 1/100, "medium R100-200 m"), (1/100, 1/40, "sharp  R40-100 m")]:
    m = (kg >= lo) & (kg < hi)
    if m.sum() < 10: continue
    r_sg = np.median(ks[m] / kg[m]); r_pg = np.median(kp[m] / kg[m])
    print(f"  {lab}: n {m.sum():6d}  steering/gyro {r_sg:.3f} (spread {np.percentile(ks[m]/kg[m],75)-np.percentile(ks[m]/kg[m],25):.2f})"
          f"  GPS/gyro {r_pg:.3f} (spread {np.percentile(kp[m]/kg[m],75)-np.percentile(kp[m]/kg[m],25):.2f})")
  for vlo, vhi in [(8, 15), (15, 22), (22, 30), (30, 40)]:
    m = (v >= vlo) & (v < vhi)
    if m.sum() > 10:
      print(f"  speed {vlo*2.237:3.0f}-{vhi*2.237:3.0f} mph: steering/gyro {np.median(ks[m]/kg[m]):.3f}  GPS/gyro {np.median(kp[m]/kg[m]):.3f}  n {m.sum()}")
