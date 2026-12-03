#!/usr/bin/env python3
"""
Post-drive report — run ON THE COMMA:
  cd /data/openpilot && PYTHONPATH=. nice /usr/local/venv/bin/python3 /data/tmp/post_drive.py [route ...]
No route = newest route on the NVMe. Old 0.10.1 baselines are cached in /data/tmp/baseline_steer.json.

Sections: steering by speed bucket (new vs old), Smart Cruise (vision/map) + DEC activity, faults.
"""
import glob, json, os, sys
import numpy as np
from openpilot.tools.lib.logreader import LogReader

ROOT = "/data/media/0/realdata"
BASELINES = ["00000096", "00000098", "00000099", "0000009b"]
CACHE = "/data/tmp/baseline_steer.json"
BUCKETS = [(8, 12), (12, 18), (18, 25), (25, 40)]   # m/s  (~18-27, 27-40, 40-56, 56-90 mph)


def segs(route, limit=None):
  s = sorted(glob.glob(f"{ROOT}/{route}--*/qlog.zst"), key=lambda p: int(p.split("--")[-1].split("/")[0]))
  return s[:limit] if limit else s


def newest_route():
  names = {os.path.basename(d).split("--")[0] for d in glob.glob(f"{ROOT}/*--*--*")}
  return sorted(names)[-1]


def flips(x):
  return (np.diff(np.sign(np.diff(x))) != 0).sum() / max(len(x) / 100, 1e-9)


def collect(route, limit=None):
  rows, scc, dec, faults, sat = [], [], [], set(), 0
  v, lat, cruise = 0.0, False, 0.0
  for s in segs(route, limit):
    try:
      for m in LogReader(s):
        w = m.which()
        if w == "carState":
          v, cruise = m.carState.vEgo, m.carState.vCruise
        elif w == "carControl":
          lat = m.carControl.latActive
        elif w == "pandaStates":
          for p in m.pandaStates:
            faults.update(str(f) for f in p.faults)
        elif w == "controlsState" and lat and v > 8:
          l = m.controlsState.lateralControlState.torqueState
          rows.append((v, l.desiredLateralAccel, l.actualLateralAccel, l.output, l.p, l.error))
          sat += int(l.saturated)
        elif w == "longitudinalPlanSP":
          sp = m.longitudinalPlanSP
          vi, mp = sp.smartCruiseControl.vision, sp.smartCruiseControl.map
          scc.append((v, cruise, str(vi.state), vi.vTarget, vi.maxPredictedLateralAccel, str(mp.state), mp.vTarget, str(sp.dec.state), sp.dec.active))
    except Exception as e:
      print(f"  (skip {os.path.basename(os.path.dirname(s))}: {e})")
  return np.array(rows) if rows else np.zeros((0, 6)), scc, faults, sat


def steer_stats(a):
  out = {}
  for lo, hi in BUCKETS:
    b = a[(a[:, 0] >= lo) & (a[:, 0] < hi)] if len(a) else a
    if len(b) < 150:
      continue
    big = np.abs(b[:, 1]) > 0.8
    r = b[big, 2] / b[big, 1] if big.sum() > 20 else np.array([np.nan])
    out[f"{lo}-{hi}"] = dict(
      n=int(len(b)), corners=int(big.sum()),
      ratio_med=float(np.nanmedian(r)), ratio_p10=float(np.nanpercentile(r, 10)) if big.sum() > 20 else float("nan"),
      out_jit=float(np.std(np.diff(b[:, 3]))), out_flips=float(flips(b[:, 3])),
      des_jit=float(np.std(np.diff(b[:, 1]))),
      rms=float(np.sqrt(((b[:, 2] - b[:, 1]) ** 2).mean())),
      kp=float(np.median(np.abs(b[:, 4]) / np.maximum(np.abs(b[:, 5]), 1e-4))))
  return out


def baseline():
  if os.path.exists(CACHE):
    return json.load(open(CACHE))
  print("computing 0.10.1 baselines once (cached)...")
  allrows = [collect(r, 15)[0] for r in BASELINES]
  base = steer_stats(np.vstack([x for x in allrows if len(x)]))
  json.dump(base, open(CACHE, "w"))
  return base


def main():
  routes = sys.argv[1:] or [newest_route()]
  base = baseline()
  for route in routes:
    a, scc, faults, sat = collect(route)
    print(f"\n===== {route}: {len(segs(route))} segments, {len(a)} engaged-steering samples >8 m/s, steerSaturated={sat}, faults={faults or 'none'}")
    st = steer_stats(a)
    print("  STEERING (new vs old 0.10.1)   corner ratio med/p10 (want ~1.0/~0.9) | output jitter | flips/100 | rms | eff. kp")
    for k, s in st.items():
      b = base.get(k)
      mph = "-".join(str(round(int(x) * 2.237)) for x in k.split("-"))
      line = f"   {mph:>6} mph n={s['n']:5d}  {s['ratio_med']:.2f}/{s['ratio_p10']:.2f}  jit {s['out_jit']:.3f}  flips {s['out_flips']:.0f}  rms {s['rms']:.3f}  kp {s['kp']:.2f}"
      if b:
        line += f"   | old {b['ratio_med']:.2f}/{b['ratio_p10']:.2f} jit {b['out_jit']:.3f} flips {b['out_flips']:.0f} rms {b['rms']:.3f} kp {b['kp']:.2f}"
      print(line)
    if not scc:
      print("  SMART CRUISE: no longitudinalPlanSP data"); continue
    n = len(scc)
    vis = [s[2] for s in scc]; mps = [s[5] for s in scc]
    def pct(lst, val): return 100.0 * sum(1 for x in lst if x == val) / n
    print(f"  SMART CRUISE VISION: " + ", ".join(f"{st_} {pct(vis, st_):.1f}%" for st_ in ("disabled", "enabled", "entering", "turning", "leaving", "overriding")))
    slow = [(s[0], s[3], s[1]) for s in scc if s[2] in ("entering", "turning") and 0 < s[3] < s[0] - 0.5]
    if slow:
      print(f"     slowed for curves at {len(slow)} samples (~{len(slow)/2:.0f}s); deepest target {min(x[1] for x in slow)*2.237:.0f} mph"
            f" from {max(x[0] for x in slow)*2.237:.0f} mph; max predicted lat accel {max(s[4] for s in scc):.2f} m/s²")
    print(f"  SMART CRUISE MAP:    " + ", ".join(f"{st_} {pct(mps, st_):.1f}%" for st_ in ("disabled", "enabled", "turning", "overriding")))
    mslow = [s for s in scc if s[5] == "turning" and 0 < s[6] < s[0] - 0.5]
    if mslow:
      print(f"     map-limited for ~{len(mslow)/2:.0f}s; lowest map target {min(s[6] for s in mslow)*2.237:.0f} mph")
    blended = sum(1 for s in scc if s[7] == "blended")
    print(f"  DEC: experimental (blended) {100*blended/n:.1f}% of the drive")


if __name__ == "__main__":
  main()
