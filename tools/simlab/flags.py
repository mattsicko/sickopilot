"""Flagged moments (flag button on the driving screen, 2026-12-04): where and what was happening.

usage (on simlab):  flags.py [route ...]     default: every route listed in /data/comma_learned/sp_bookmarks.jsonl
For each userBookmark in the route's logs: segment, local time, GPS position, speed, engaged state, what the curve
controller (map_curve cloudlog) and the car were doing in the 15 s before the tap, and a sim TRACE hint.
Results are cached in /data/out/flags/<route>.<segments>seg.txt (delete to redo).
"""
import glob, json, os, sys, time
from multiprocessing import Pool
import numpy as np
from openpilot.tools.lib.logreader import LogReader

os.environ.setdefault("TZ", "America/New_York"); time.tzset()   # simlab runs on UTC; show local time
MPH = 2.23694
LOGS, OUT = "/data/logs", "/data/out/flags"
BOOKMARKS = "/data/comma_learned/sp_bookmarks.jsonl"
BEFORE_S = 15.0
os.makedirs(OUT, exist_ok=True)


def seg_no(p):
  return int(p.split("--")[-1].split("/")[0])


def scan(path):
  """one segment -> (bookmark times, compact 2 Hz state rows)"""
  marks, rows, st = [], [], {}
  last = 0.0
  try:
    for m in LogReader(path, sort_by_time=True):
      w = m.which(); t = m.logMonoTime * 1e-9
      if w == "userBookmark":
        marks.append(t)
      elif w == "carState":
        cs = m.carState
        st.update(v=cs.vEgo, a=cs.aEgo, gas=cs.gasPressed, brake=cs.brakePressed, steer=cs.steeringPressed,
                  angle=cs.steeringAngleDeg)
      elif w == "carControl":
        st.update(lat=m.carControl.latActive, lon=m.carControl.longActive)
      elif w == "gpsLocationExternal" and m.gpsLocationExternal.hasFix:
        g = m.gpsLocationExternal; st.update(lat_deg=g.latitude, lon_deg=g.longitude)
      elif w == "longitudinalPlan":
        st.update(a_plan=m.longitudinalPlan.aTarget)
      if w == "carState" and t - last >= 0.5 and "v" in st:
        last = t; rows.append((t, dict(st)))
  except Exception as e:
    print("skip", path, str(e)[:80], file=sys.stderr)
  return path, marks, rows


def wall_offset(route_paths):
  """logMonoTime -> wall clock, from the first gpsLocationExternal unixTimestampMillis"""
  for p in route_paths[:3]:
    try:
      for m in LogReader(p, sort_by_time=True):
        if m.which() == "gpsLocationExternal" and m.gpsLocationExternal.hasFix and m.gpsLocationExternal.unixTimestampMillis:
          return m.gpsLocationExternal.unixTimestampMillis * 1e-3 - m.logMonoTime * 1e-9
    except Exception:
      pass
  return None


def review(route):
  paths = sorted(glob.glob(f"{LOGS}/{route}--*/rlog.zst"), key=seg_no)
  if not paths:
    return f"{route}: no logs on simlab yet\n"
  with Pool(min(16, len(paths))) as pool:
    res = pool.map(scan, paths)
  off = wall_offset(paths)
  rows = [r for _, _, rr in res for r in rr]
  out = []
  for path, marks, _ in res:
    for tm in marks:
      before = [s for t, s in rows if tm - BEFORE_S <= t <= tm]
      now = min(rows, key=lambda r: abs(r[0] - tm))[1] if rows else {}
      when = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(tm + off)) if off else "?"
      vs = [s["v"] * MPH for s in before]
      line = (f"FLAG {route} segment {seg_no(path)}  {when}  at {now.get('lat_deg', 0):.6f},{now.get('lon_deg', 0):.6f}\n"
              f"  now: {now.get('v', 0) * MPH:.0f} mph, accel {now.get('a', 0):+.2f} m/s2, steering angle {now.get('angle', 0):+.0f} deg, "
              f"steer {'ON' if now.get('lat') else 'off'}, cruise {'ON' if now.get('lon') else 'off'}"
              f"{', GAS' if now.get('gas') else ''}{', BRAKE' if now.get('brake') else ''}\n")
      if before:
        a = [s["a"] for s in before]
        line += (f"  last {BEFORE_S:.0f} s: speed {min(vs):.0f}-{max(vs):.0f} mph, accel {min(a):+.2f}..{max(a):+.2f}, "
                 f"driver gas {sum(s.get('gas', False) for s in before)}/brake {sum(s.get('brake', False) for s in before)}/"
                 f"steer {sum(s.get('steer', False) for s in before)} of {len(before)} samples\n")
      line += f"  dig in: drive_review.py {route} {max(seg_no(path) - 1, 0)} {seg_no(path)}\n"
      out.append(line)
  return "".join(out) if out else ""


if __name__ == "__main__":
  routes = sys.argv[1:]
  if not routes and os.path.exists(BOOKMARKS):
    named = {json.loads(l).get("route") for l in open(BOOKMARKS) if l.strip()} - {None}
    # the flag button before 2026-12-04 evening kept the FIRST drive's name while the screen app stayed up across
    # drives, so a flag may sit in any later drive: search every route from the oldest named one on (route names
    # start with an increasing hex counter)
    all_routes = sorted({os.path.basename(d).rsplit("--", 1)[0] for d in glob.glob(f"{LOGS}/*--*--*")})
    first = min((r.split("--")[0] for r in named if "--" in r), default=None)
    routes = sorted(r for r in all_routes if first is not None and r.split("--")[0] >= first) if first else sorted(named)
  for r in routes:
    nseg = len(glob.glob(f"{LOGS}/{r}--*/rlog.zst"))
    cache = f"{OUT}/{r}.{nseg}seg.txt"   # redone when more of the drive's segments arrive
    if not os.path.exists(cache):
      txt = review(r)
      if "no logs on simlab yet" not in txt:   # empty file = route checked, no flags
        open(cache, "w").write(txt)
    else:
      txt = open(cache).read()
    print(txt, end="")
