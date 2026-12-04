"""Per-turn review of a real drive: what the car did and why (map_curve cloudlog events, plan source).
usage: drive_review.py <route> <seg_from> <seg_to>"""
import sys, json, glob
import numpy as np
from openpilot.tools.lib.logreader import LogReader
MPH = 2.23694
route, s0, s1 = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
rows = []; st = {"why": "-", "rec": 0, "src": "-", "road": "", "lead": 0, "lat": 0, "lon": 0, "acc": 0.0, "en": 0, "yaw": 0.0, "vt": 99, "cr": 0}
for seg in range(s0, s1 + 1):
  for p in glob.glob(f"/data/logs/{route}--{seg}/rlog.zst"):
    for m in LogReader(p, sort_by_time=True):
      w = m.which(); t = m.logMonoTime * 1e-9
      if w == "logMessage":
        try:
          j = json.loads(m.logMessage)
          if isinstance(j.get("msg"), dict) and j["msg"].get("event") == "map_curve":
            e = j["msg"]; st.update(why=e["why"], rec=int(e["recorded"]), vt=e["v_target"])
        except Exception:
          pass
      elif w == "longitudinalPlanSP":
        st["src"] = str(m.longitudinalPlanSP.longitudinalPlanSource)
      elif w == "liveMapDataSP":
        st["road"] = m.liveMapDataSP.roadName
      elif w == "radarState":
        l = m.radarState.leadOne; st["lead"] = int(l.status and l.dRel < 60)
      elif w == "gpsLocationExternal":
        st["lat"], st["lon"] = m.gpsLocationExternal.latitude, m.gpsLocationExternal.longitude
      elif w == "carControl":
        st["acc"] = m.carControl.actuators.accel; st["en"] = int(m.carControl.longActive)
      elif w == "livePose":
        st["yaw"] = m.livePose.angularVelocityDevice.z
      elif w == "carState":
        cs = m.carState; st["cr"] = cs.cruiseState.speed
        rows.append((t, cs.vEgo, cs.aEgo, st["acc"], abs(st["yaw"]) * cs.vEgo, st["en"], st["lead"], st["why"], st["rec"], st["src"], st["road"], st["lat"], st["lon"], st["vt"], st["cr"]))
t = np.array([r[0] for r in rows]); v = np.array([r[1] for r in rows]); acc = np.array([r[3] for r in rows])
alat = np.array([r[4] for r in rows]); en = np.array([r[5] for r in rows]); cr = np.array([r[14] for r in rows])
# turns: |a_lat| > 1.0 m/s^2 runs, engaged, > 15 mph
k = np.convolve(alat, np.ones(25) / 25, mode="same")
turn = (k > 1.0) & (en == 1) & (v > 15 / MPH)
idx = np.flatnonzero(np.diff(turn.astype(int)) == 1)
print(f"{'time':>6} {'road':22s} {'rec':3s} {'in':>3}->{'min':>3}->{'+10s':>4} {'cruise':>6} {'alat':>4} {'brk_bef':>7} {'brk_in':>6} {'why/src at peak brake':34s} lead  gps")
for i0 in idx:
  i1 = i0 + np.argmax(~turn[i0:]) if (~turn[i0:]).any() else len(t) - 1
  if t[i1] - t[i0] < 1.5:
    continue
  pre = (t > t[i0] - 8) & (t < t[i0]); inn = (t >= t[i0]) & (t <= t[i1]); post = (t > t[i1]) & (t < t[i1] + 10)
  v_in = v[pre][0] if pre.any() else v[i0]
  b_pre = acc[pre].min() if pre.any() else 0; b_in = acc[inn].min()
  j = np.flatnonzero(inn | pre)[np.argmin(acc[inn | pre])]
  r = rows[j]
  v_after = v[post][-1] if post.any() else v[i1]
  flag = ""
  if b_in < -1.0 and b_in <= b_pre: flag += " <<MID-TURN BRAKE"
  if post.any() and v_after < v[inn].min() * 1.05 and cr[i1] * 0.44704 * 0 + v_after < (cr[i1] / 3.6 if cr[i1] > 0 else 99) - 4: flag += " <<NO PICKUP"
  print(f"{t[i0]-t[0]:6.0f} {r[10][:22]:22s} {rows[i0][8]:3d} {v_in*MPH:3.0f}->{v[inn].min()*MPH:3.0f}->{v_after*MPH:4.0f} {cr[i0]/1.609:6.0f} {k[inn].max():4.1f} {b_pre:7.2f} {b_in:6.2f} {(r[7]+'/'+r[9])[:34]:34s} {r[6]:4d}  {r[11]:.5f},{r[12]:.5f}{flag}")
