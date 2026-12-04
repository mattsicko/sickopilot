"""find approaches to a slower lead under openpilot long control: distance at first braking, peak braking"""
import glob, os, sys, numpy as np
from multiprocessing import Pool
from openpilot.tools.lib.logreader import LogReader

def seg_rows(p):
  rows = []; st = {}
  try:
    for m in LogReader(p, sort_by_time=True):
      w = m.which()
      if w == "carControl":
        st["en"] = m.carControl.longActive; st["acc"] = m.carControl.actuators.accel
      elif w == "carState":
        st["v"] = m.carState.vEgo; st["gas"] = m.carState.gasPressed; st["brk"] = m.carState.brakePressed
      elif w == "radarState" and "en" in st and "v" in st:
        l = m.radarState.leadOne
        rows.append((m.logMonoTime * 1e-9, st["en"], st["acc"], st["v"], l.status, l.dRel, l.vRel, l.aLeadK, st["gas"], st["brk"]))
  except Exception as e:
    return p, None
  return p, np.array(rows, dtype=float)

def events(rows):
  t, en, acc, v, stt, d, vr, al, gas, brk = rows.T
  out = []; i = 0; n = len(t)
  while i < n:
    # start of an approach: engaged, lead seen, closing fast (> 4 m/s ~ 9 mph slower)
    if en[i] and stt[i] and vr[i] < -4.0 and d[i] > 15 and v[i] > 10:
      j = i
      while j < n and en[j] and stt[j] and vr[j] < -0.5 and not brk[j]:
        j += 1
      if j - i > 20:
        seg = slice(i, j)
        a = acc[seg]
        k = np.argmin(a)
        fb = np.flatnonzero(a < -0.5)
        out.append(dict(t0=t[i], dur=t[j - 1] - t[i], v0=v[i], d0=d[i], dv0=-vr[i], amin=a[k], d_at_min=d[i + k],
                        dv_at_min=-vr[i + k], ttc_at_min=d[i + k] / max(-vr[i + k], 0.1),
                        d_first_brake=d[i + fb[0]] if len(fb) else np.nan,
                        jerk=float(np.min(np.diff(a)) * 20) if len(a) > 2 else 0, cut_in=d[i] < 30, driver_brake=bool(brk[min(j, n - 1)])))
      i = j + 1
    else:
      i += 1
  return out

if __name__ == "__main__":
  segs = sorted(glob.glob("/data/logs/*/rlog.zst"))
  with Pool(os.cpu_count()) as pool:
    res = pool.map(seg_rows, segs, chunksize=1)
  allev = []
  for p, r in res:
    if r is None or not len(r): continue
    for e in events(r):
      e["seg"] = p.split("/")[-2]; allev.append(e)
  allev.sort(key=lambda e: e["amin"])
  print(f"{len(allev)} approaches to a slower car under cruise")
  print("seg                          v0mph  dist0  slower  firstBrake@  peakBrake  @dist  @closing  TTC   cutin drvBrake")
  for e in allev[:40]:
    print(f"{e['seg']:28s} {e['v0']*2.237:5.0f} {e['d0']:6.0f}m {e['dv0']*2.237:5.0f}mph {e['d_first_brake']:8.0f}m {e['amin']:+8.2f}  {e['d_at_min']:5.0f}m {e['dv_at_min']*2.237:5.0f}mph {e['ttc_at_min']:5.1f}s {str(e['cut_in']):5s} {e['driver_brake']}")
  import pickle; pickle.dump(allev, open("/data/out/lead_events.pkl", "wb"))
