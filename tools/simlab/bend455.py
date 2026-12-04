import glob, numpy as np
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control import map_curve as M
from openpilot.sunnypilot.selfdrive.controls.lib.road_ahead import BendMemory
route = "000000ac--8d7ebc961b"
segs = sorted(glob.glob(f"/data/tracks/{route}--*.npz"), key=lambda p: int(p.split("--")[-1][:-4]))
T = {k: [] for k in ("t", "lat", "lon", "v", "k", "hdg")}
for p in segs:
  d = dict(np.load(p))
  if "lat" in d:
    for k in T: T[k].append(d[k])
d = {k: np.concatenate(v) for k, v in T.items()}
s = np.concatenate([[0], np.cumsum(np.clip(np.diff(d["t"]), 0, 0.5) * d["v"][1:])]) / 1609.34
med = lambda x: np.median(np.lib.stride_tricks.sliding_window_view(np.pad(x, 5, mode="edge"), 11), axis=1)
k1 = med(d["k"]); a1 = d["v"] ** 2 * k1
mem = BendMemory("/data/out/bendmem.sqlite")
MPH = 2.23694
for lo, hi in ((45.2, 46.0), (46.9, 47.7)):
  w = np.where((s > lo) & (s < hi))[0]
  i = w[np.argmax(a1[w])]
  km = mem.lookup(np.array([d["lat"][i]]), np.array([d["lon"][i]]), np.array([d["hdg"][i]]))[0]
  ks, kg = km * M.MEM_SHARP, km / M.MEM_GENTLE
  vs, vg = float(M.curve_speed(ks)), float(M.curve_speed(kg))
  v_plan = min(0.5 * (vs + vg), vs + M.DV_FIX)
  print(f"bend at {d['lat'][i]:.5f},{d['lon'][i]:.5f} (mile {s[i]:.1f})")
  print(f"  you:   {d['v'][i]*MPH:4.0f} mph on radius {1/k1[i]:4.0f} m  -> turning force {a1[i]:.2f} m/s^2 ({a1[i]/9.81:.2f} g)")
  print(f"  memory radius {1/km:4.0f} m  (planning range R{1/ks:.0f}-R{1/kg:.0f})")
  print(f"  model: {v_plan*MPH:4.0f} mph -> turning force on the real bend {v_plan**2*k1[i]:.2f} m/s^2 ({v_plan**2*k1[i]/9.81:.2f} g); "
        f"rule allows {float(M.a_lat_at(v_plan)):.2f} at that speed")
