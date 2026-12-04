"""closed-loop replay of approaches to a slower car: stock MPC vs stock MPC + LeadApproach shaper"""
import os, sys, pickle, numpy as np
from types import SimpleNamespace as NS
from multiprocessing import Pool
from openpilot.tools.lib.logreader import LogReader
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, get_T_FOLLOW, T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan
from openpilot.selfdrive.modeld.constants import ModelConstants
def get_max_accel(v_ego):
  return np.interp(v_ego, [0., 10.0, 25., 40.], [1.6, 1.2, 0.8, 0.6])
from openpilot.sunnypilot.selfdrive.controls.lib.lead_approach import LeadApproach
from cereal import log
DT = 0.05
AGGR = log.LongitudinalPersonality.aggressive
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]
LAG = 0.35
ACT_DELAY = 0.15

def load(seg):
  rows = []; st = {}
  for m in LogReader(f"/data/logs/{seg}/rlog.zst", sort_by_time=True):
    w = m.which()
    if w == "carState": st["v"] = m.carState.vEgo; st["vc"] = m.carState.vCruise; st["a"] = m.carState.aEgo
    elif w == "carControl": st["cmd"] = m.carControl.actuators.accel; st["en"] = m.carControl.longActive
    elif w == "radarState" and "v" in st and "cmd" in st:
      l = m.radarState.leadOne
      rows.append((m.logMonoTime * 1e-9, st["v"], st["a"], st["vc"] / 3.6, st["cmd"], st["en"], l.status, l.dRel, l.vRel, l.aLeadK))
  return np.array(rows, dtype=float)

def run(r, i0, i1, shaped, scen=None):
  t, v_log, a_log, vc, cmd, en, stt, d, vr, al = r.T
  # lead absolute trajectory from the log
  x_ego_log = np.concatenate([[0], np.cumsum(np.diff(t) * v_log[1:])])
  lead_x = x_ego_log + d; lead_v = v_log + vr
  mpc = LongitudinalMpc(dt=DT)
  sh = LeadApproach(DT)
  x, v, a = 0.0, v_log[i0], a_log[i0]
  x_off = x_ego_log[i0]
  a_des, v_f = a, v
  q = [a] * int(ACT_DELAY / DT + 1)
  out = []
  tt = t[i0]
  k = i0
  while tt < t[i1]:
    while k + 1 < len(t) and t[k + 1] <= tt: k += 1
    if stt[k]:
      lead = NS(status=True, dRel=float(lead_x[k] - x_off - x), vRel=float(lead_v[k] - v), vLead=float(lead_v[k]), aLeadK=float(al[k]), aLeadTau=1.5,
                yRel=0.0, vLeadK=float(lead_v[k]), modelProb=1.0, radar=True, fcw=False)
    else:
      lead = NS(status=False, aLeadTau=1.5, dRel=0.0, vRel=0.0, vLead=0.0, aLeadK=0.0, yRel=0.0, vLeadK=0.0, modelProb=0.0, radar=False, fcw=False)
    rs = NS(leadOne=lead, leadTwo=NS(status=False, aLeadTau=1.5, dRel=0.0, vRel=0.0, vLead=0.0, aLeadK=0.0, yRel=0.0, vLeadK=0.0, modelProb=0.0, radar=False, fcw=False))
    mpc.set_weights(False, personality=AGGR)
    mpc.set_cur_state(v_f, a_des)
    z = np.zeros(len(T_IDXS_MPC))
    mpc.update(rs, float(vc[k]), z, z, z, z, personality=AGGR)
    v_traj = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, mpc.v_solution)
    a_traj = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, mpc.a_solution)
    a_prev = a_des
    a_des = float(np.interp(DT, CONTROL_N_T_IDX, a_traj))
    v_f = v_f + DT * (a_des + a_prev) / 2.0
    a_t, _ = get_accel_from_plan(v_traj, a_traj, CONTROL_N_T_IDX, action_t=0.3 + DT, vEgoStopping=0.5)
    a_t = float(np.clip(a_t, -3.5, get_max_accel(v)))
    if shaped:
      a_t = sh.update(a_t, v, lead, get_T_FOLLOW(AGGR))
      if sh.active:
        v_f, a_des = v, a_t
    q.append(a_t); a_cmd_eff = q.pop(0)
    a += (a_cmd_eff - a) * DT / LAG
    v = max(v + a * DT, 0.0); x += v * DT
    out.append((tt, a_t, v, lead.dRel if lead.status else np.nan, -lead.vRel if lead.status else np.nan, sh.active))
    tt += DT
  return np.array(out, dtype=float)

def metrics(o):
  tt, a, v, d, cl, act = o.T
  ok = np.isfinite(d)
  ttc = np.where(ok & (cl > 0.3), d / np.maximum(cl, 0.3), np.inf)
  jerk = np.diff(a) / DT
  fb = np.flatnonzero(a < -0.3)
  return dict(amin=a.min(), jerk_min=jerk.min() if len(jerk) else 0, d_onset=d[fb[0]] if len(fb) and ok[fb[0]] else np.nan,
              gap_min=np.nanmin(d) if ok.any() else np.nan, ttc_min=ttc.min(), v_end=v[-1])

def trace(seg, t0, dur):
  import openpilot.sunnypilot.selfdrive.controls.lib.lead_approach as LA
  r = load(seg); t = r[:, 0]
  i0 = np.searchsorted(t, t0 - 8); i1 = np.searchsorted(t, t0 + dur + 8)
  for shaped in (False, True):
    o = run(r, i0, i1, shaped)
    print("== shaped" if shaped else "== stock")
    j = np.concatenate([[0], np.diff(o[:, 1]) / DT])
    for k in range(0, len(o), 5):
      if np.nanmin(j[k:k+5]) < -3 or k % 20 == 0:
        print(f"  t{o[k,0]-t0:+6.1f} a {o[k,1]:+5.2f} v {o[k,2]*2.237:4.0f} d {o[k,3]:5.0f} cl {o[k,4]*2.237:5.1f} act {int(o[k,5])} minjerk {np.nanmin(j[k:k+5]):+6.1f}")


def one(ev):
  seg = ev["seg"]
  try:
    r = load(seg)
  except Exception as e:
    return seg, None
  t = r[:, 0]
  i0 = max(0, np.searchsorted(t, ev["t0"] - 8)); i1 = min(len(t) - 1, np.searchsorted(t, ev["t0"] + ev["dur"] + 8))
  if not r[i0:i1, 5].all():   # need cruise engaged throughout the window (log driver braking ends windows)
    i1 = i0 + max(np.argmin(r[i0:i1, 5]) - 1, 10)
  # fidelity: logged command over the window
  base = run(r, i0, i1, False); new = run(r, i0, i1, True)
  logged = dict(amin=r[i0:i1, 4].min())
  return seg, (ev, logged, metrics(base), metrics(new), base, new)

if __name__ == "__main__" and os.getenv("TRACE"):
  evs = pickle.load(open("/data/out/lead_events.pkl", "rb"))
  e = [e for e in evs if e["seg"] == os.getenv("TRACE")][0]
  trace(e["seg"], e["t0"], e["dur"]); sys.exit()
if __name__ == "__main__":
  evs = pickle.load(open("/data/out/lead_events.pkl", "rb"))
  evs = [e for e in evs if e["amin"] < -0.3]
  with Pool(os.cpu_count()) as pool:
    res = pool.map(one, evs, chunksize=1)
  print(f"{'segment':26s} {'v0':>3s} {'d0':>4s} | logged | stock-sim: peak  jerk onset@ minGap TTCmin | smooth: peak  jerk onset@ minGap TTCmin")
  allr = []
  for seg, rr in res:
    if rr is None: continue
    ev, lg, b, n, _, _ = rr
    allr.append(rr)
    print(f"{seg:26s} {ev['v0']*2.237:3.0f} {ev['d0']:4.0f} | {lg['amin']:+5.2f}  |  {b['amin']:+5.2f} {b['jerk_min']:+5.1f} {b['d_onset']:5.0f}m {b['gap_min']:5.0f}m {b['ttc_min']:5.1f}s | "
          f"{n['amin']:+5.2f} {n['jerk_min']:+5.1f} {n['d_onset']:5.0f}m {n['gap_min']:5.0f}m {n['ttc_min']:5.1f}s")
  pickle.dump(allr, open("/data/out/sim_lead.pkl", "wb"))
