"""Second-by-second timeline around every flagged moment (flag button): what the car and cruise control were doing.
usage: flag_detail.py <route> [<route> ...]   (on simlab)   BEFORE=20 AFTER=5 seconds"""
import glob, json, os, sys
from multiprocessing import Pool
import numpy as np
from openpilot.tools.lib.logreader import LogReader
MPH = 2.23694
BEFORE, AFTER = float(os.getenv("BEFORE", "20")), float(os.getenv("AFTER", "5"))


def scan(p):
  marks, rows, st = [], [], dict(src="-", why="-", vt=99.0, rec=0, lim=0.0, road="", lead="", acc=0.0, en=0, yaw=0.0, mca=0.0, ws=0)
  for m in LogReader(p, sort_by_time=True):
    w = m.which(); t = m.logMonoTime * 1e-9
    if w == "userBookmark":
      marks.append(t)
    elif w == "logMessage":
      try:
        j = json.loads(m.logMessage)
        if isinstance(j.get("msg"), dict) and j["msg"].get("event") == "map_curve":
          e = j["msg"]; st.update(why=e["why"], rec=int(e["recorded"]), vt=e["v_target"], mca=e.get("a_cmd", 0.0), ws=int(e.get("with_stock", 0)))
      except Exception:
        pass
    elif w == "longitudinalPlanSP":
      st["src"] = str(m.longitudinalPlanSP.longitudinalPlanSource)
    elif w == "liveMapDataSP":
      d = m.liveMapDataSP; st["road"] = d.roadName; st["lim"] = d.speedLimit if d.speedLimitValid else 0.0
    elif w == "radarState":
      l = m.radarState.leadOne
      st["lead"] = f"{l.dRel:3.0f}m {l.vLead * MPH:2.0f}mph" if l.status and l.dRel < 100 else ""
    elif w == "carControl":
      st["acc"] = m.carControl.actuators.accel; st["en"] = int(m.carControl.longActive)
    elif w == "livePose":
      st["yaw"] = m.livePose.angularVelocityDevice.z
    elif w == "carState":
      cs = m.carState
      rows.append((t, cs.vEgo, cs.aEgo, st["acc"], abs(st["yaw"]) * cs.vEgo, st["en"], st["src"], st["why"], st["vt"],
                   st["rec"], st["lim"], st["lead"], int(cs.gasPressed), int(cs.brakePressed), int(cs.steeringPressed),
                   cs.cruiseState.speed, st["road"], st["mca"], st["ws"]))
  return marks, rows


def route_flags(route):
  paths = sorted(glob.glob(f"/data/logs/{route}--*/rlog.zst"), key=lambda p: int(p.split("--")[-1].split("/")[0]))
  with Pool(min(16, len(paths))) as pool:
    res = pool.map(scan, paths)
  marks = [t for m, _ in res for t in m]
  rows = [r for _, rr in res for r in rr]
  t = np.array([r[0] for r in rows])
  for n, tm in enumerate(marks, 1):
    print(f"\n=== {route} flag {n}  (road: {rows[int(np.argmin(abs(t - tm)))][16] or '?'})")
    print(f"{'s':>4} {'mph':>4} {'accel':>6} {'cmd':>6} {'alat':>4} {'eng':>3} {'plan source':16s} {'curve ctl':11s} {'tgt':>4} {'mc_a':>5} {'stk':>3} {'rec':>3} {'limit':>5} {'lead':12s} driver")
    last = -99
    for r in rows:
      dt = r[0] - tm
      if -BEFORE <= dt <= AFTER and dt - last >= 1.0:
        last = dt
        drv = "".join(s for s, f in (("GAS ", r[12]), ("BRAKE ", r[13]), ("STEER", r[14])) if f)
        print(f"{dt:4.0f} {r[1] * MPH:4.0f} {r[2]:6.2f} {r[3]:6.2f} {r[4]:4.1f} {r[5]:3d} {r[6][:16]:16s} {r[7][:11]:11s} "
              f"{min(r[8] * MPH, 99):4.0f} {r[17]:5.2f} {r[18]:3d} {r[9]:3d} {r[10] * MPH:5.0f} {r[11]:12s} {drv}{'  <== TAP' if abs(dt) < 0.5 else ''}")


if __name__ == "__main__":
  for r in sys.argv[1:]:
    route_flags(r)
