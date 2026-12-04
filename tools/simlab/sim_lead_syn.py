import sys, numpy as np
sys.argv = [sys.argv[0]]
exec(open("/opt/scripts/sim_lead.py").read().split('if __name__ == "__main__" and os.getenv("TRACE")')[0])
MPH = 0.44704
def scen(name, v0, lead_fn, T=25.0, appear=0.0):
  t = np.arange(0, T, 0.05); v_log = np.full_like(t, v0); x_ego = v0 * t
  lx, lv, la, st = [], [], [], []
  for tt in t:
    x_, v_, a_ = lead_fn(tt); lx.append(x_); lv.append(v_); la.append(a_); st.append(tt >= appear)
  lx, lv, la, st = map(np.array, (lx, lv, la, st))
  r = np.stack([t, v_log, np.zeros_like(t), np.full_like(t, 80 * MPH), np.zeros_like(t), np.ones_like(t), st.astype(float),
                lx - x_ego, lv - v_log, la], 1)
  b = run(r, 0, len(t) - 1, False); n = run(r, 0, len(t) - 1, True)
  mb, mn = metrics(b), metrics(n)
  print(f"{name:42s} stock: peak {mb['amin']:+5.2f} minGap {mb['gap_min']:5.1f}m TTCmin {mb['ttc_min']:4.1f}s | smooth: peak {mn['amin']:+5.2f} minGap {mn['gap_min']:5.1f}m TTCmin {mn['ttc_min']:4.1f}s  crash={'YES' if np.nanmin(n[:,3]) < 1 else 'no'}")
def const(x0, v):
  return lambda tt: (x0 + v * tt, v, 0.0)
def braking(x0, v, a, t_on):
  def f(tt):
    if tt < t_on: return x0 + v * tt, v, 0.0
    dt = tt - t_on; vv = max(v + a * dt, 0.0); ts = min(dt, v / -a)
    return x0 + v * t_on + v * ts + 0.5 * a * ts * ts, vv, a if vv > 0 else 0.0
  return f
scen("cut-in 20 m ahead, 65 -> 55 mph", 65 * MPH, const(20, 55 * MPH))
scen("cut-in 12 m ahead, 70 -> 60 mph", 70 * MPH, const(12, 60 * MPH))
scen("lead 40 m @60 slams brakes -4 m/s2", 60 * MPH, braking(40, 60 * MPH, -4.0, 2.0))
scen("lead 30 m @45 brakes -6 m/s2", 45 * MPH, braking(30, 45 * MPH, -6.0, 2.0))
scen("stopped traffic seen at 150 m, 70 mph", 70 * MPH, const(150, 0.0))
scen("stopped traffic seen at 100 m, 55 mph", 55 * MPH, const(100, 0.0))
scen("slow truck 55 mph seen at 180 m, 75 mph", 75 * MPH, const(180, 55 * MPH), T=40)
scen("car 62 mph seen at 150 m, 70 mph", 70 * MPH, const(150, 62 * MPH), T=40)
scen("car 45 mph seen at 120 m, 60 mph", 60 * MPH, const(120, 45 * MPH), T=40)
