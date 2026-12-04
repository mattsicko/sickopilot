import sys, numpy as np
from openpilot.tools.lib.logreader import LogReader
for seg in sys.argv[1:]:
  st = {}; last = -9
  print("==", seg)
  print("   t     v mph  dist  slower  cmd    mpc?   e2e    exp  pers")
  for m in LogReader(f"/data/logs/{seg}/rlog.zst", sort_by_time=True):
    w = m.which()
    if w == "carControl": st["acc"] = m.carControl.actuators.accel; st["en"] = m.carControl.longActive
    elif w == "carState": st["v"] = m.carState.vEgo; st["brk"] = m.carState.brakePressed
    elif w == "selfdriveState": st["exp"] = m.selfdriveState.experimentalMode; st["pers"] = str(m.selfdriveState.personality)[:4]
    elif w == "modelV2": st["e2e"] = m.modelV2.action.desiredAcceleration
    elif w == "longitudinalPlan": st["at"] = m.longitudinalPlan.aTarget; st["src"] = str(m.longitudinalPlan.longitudinalPlanSource) if hasattr(m.longitudinalPlan, "longitudinalPlanSource") else ""
    elif w == "radarState" and "v" in st:
      t = m.logMonoTime * 1e-9
      l = m.radarState.leadOne
      if not l.status or l.vRel > -0.5 or not st.get("en"): continue
      if t - last < 1.0: continue
      last = t
      print(f"  {t%10000:7.1f} {st['v']*2.237:5.0f} {l.dRel:5.0f}m {-l.vRel*2.237:5.1f} {st.get('acc',0):+6.2f} {st.get('at',0):+6.2f} {st.get('e2e',0):+6.2f}  {int(st.get('exp',0))}    {st.get('pers','')}  {'DRIVER BRAKE' if st.get('brk') else ''}")
