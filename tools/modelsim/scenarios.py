#!/usr/bin/env python3
"""
Find scenario clips in your drives (simlab rlogs) for the model comparison.

  scenarios.py <route> [<route> ...]   -> /data/modelsim/scenarios.json (merged with existing entries)

Per segment a 10 Hz summary is cached in /data/modelsim/scan/<route>--<seg>.npz. Scenario types (ground truth = the car's
own sensors, not any model):
  sharp_bend    lateral accel >= 1.8 m/s^2 (gyro x speed), > 20 mph
  s_curve       left and right lobes >= 1.2 m/s^2 within 6 s
  hwy_curve     > 55 mph and lateral accel >= 1.2
  lead_brake    radar lead decelerating <= -1.5 m/s^2 within 60 m
  cut_in        radar lead appears closer than 25 m (no lead the second before)
  stop_go       a stop (< 0.5 m/s for 2 s+) - clip covers braking to the stop and pulling away
  turn          intersection turn: |yaw rate| >= 0.25 rad/s below 25 mph
  no_lines      the logged model's lane-line confidence < 0.3 on both sides for 3 s+ above 25 mph
  night         sun more than 6 deg below the horizon, > 25 mph
  takeover      driver steering or braking while openpilot steering was on, > 15 mph
  flag          your flag button
Each clip: 12 s before the moment (5 s of it warm-up for the model's memory) to 6 s after.
"""
import glob, json, math, os, sys
from multiprocessing import Pool
import numpy as np

sys.path.insert(0, "/opt/sp")
from openpilot.tools.lib.logreader import LogReader  # noqa: E402

ROOT = "/data/modelsim"
PRE, POST, WARM = 12.0, 6.0, 5.0
MPH = 2.23694
COLS = ["t", "v", "a", "yaw", "lat", "long", "steer", "gas", "brake", "lead", "d_rel", "v_rel", "a_lead", "lp1", "lp2",
        "lat_deg", "lon_deg", "unix", "mark"]


def seg_no(p):
  return int(p.split("--")[-1].split("/")[0])


def scan(path):
  seg = path.split("/")[-2]
  cache = f"{ROOT}/scan/{seg}.npz"
  if os.path.exists(cache):
    return seg
  st = dict(v=0.0, a=0.0, yaw=0.0, lat=0, long=0, steer=0, gas=0, brake=0, lead=0, d_rel=0.0, v_rel=0.0, a_lead=0.0,
            lp1=1.0, lp2=1.0, lat_deg=0.0, lon_deg=0.0, unix=0.0, mark=0)
  rows, last = [], 0.0
  try:
    for m in LogReader(path, sort_by_time=True):
      w = m.which(); t = m.logMonoTime * 1e-9
      if w == "carState":
        cs = m.carState
        st.update(v=cs.vEgo, a=cs.aEgo, steer=int(cs.steeringPressed), gas=int(cs.gasPressed), brake=int(cs.brakePressed))
      elif w == "livePose":
        st["yaw"] = m.livePose.angularVelocityDevice.z
      elif w == "carControl":
        st.update(lat=int(m.carControl.latActive), long=int(m.carControl.longActive))
      elif w == "radarState":
        l = m.radarState.leadOne
        st.update(lead=int(l.status), d_rel=l.dRel, v_rel=l.vRel, a_lead=l.aLeadK)
      elif w == "modelV2" and len(m.modelV2.laneLineProbs) == 4:
        st.update(lp1=m.modelV2.laneLineProbs[1], lp2=m.modelV2.laneLineProbs[2])
      elif w == "gpsLocationExternal" and m.gpsLocationExternal.hasFix:
        g = m.gpsLocationExternal; st.update(lat_deg=g.latitude, lon_deg=g.longitude, unix=g.unixTimestampMillis * 1e-3 - t)
      elif w == "userBookmark":
        st["mark"] = 1
      if w == "carState" and t - last >= 0.1:
        last = t
        rows.append([t] + [st[c] for c in COLS[1:]])
        st["mark"] = 0
  except Exception as e:
    print("skip", seg, str(e)[:60], file=sys.stderr)
  a = np.array(rows, dtype=np.float64) if rows else np.zeros((0, len(COLS)))
  os.makedirs(f"{ROOT}/scan", exist_ok=True)
  np.savez_compressed(cache, data=a, seg=seg_no(path))
  return seg


def sun_elevation(lat, lon, unix):
  """approximate solar elevation, degrees"""
  d = unix / 86400.0 + 2440587.5 - 2451545.0
  g = math.radians((357.529 + 0.98560028 * d) % 360); q = (280.459 + 0.98564736 * d) % 360
  L = math.radians((q + 1.915 * math.sin(g) + 0.020 * math.sin(2 * g)) % 360); e = math.radians(23.439 - 0.00000036 * d)
  ra = math.atan2(math.cos(e) * math.sin(L), math.cos(L)); dec = math.asin(math.sin(e) * math.sin(L))
  gmst = (18.697374558 + 24.06570982441908 * d) % 24
  ha = math.radians((gmst * 15 + lon) % 360) - ra
  la = math.radians(lat)
  return math.degrees(math.asin(math.sin(la) * math.sin(dec) + math.cos(la) * math.cos(dec) * math.cos(ha)))


def runs(mask, min_len):
  """start/end indices of True runs at least min_len samples long"""
  m = np.r_[False, mask, False].astype(int); d = np.diff(m)
  s, e = np.flatnonzero(d == 1), np.flatnonzero(d == -1)
  return [(a, b) for a, b in zip(s, e) if b - a >= min_len]


def find(route):
  files = sorted(glob.glob(f"{ROOT}/scan/{route}--*.npz"), key=lambda p: int(p.split("--")[-1][:-4]))
  parts, segs = [], []
  for f in files:
    z = np.load(f)
    if len(z["data"]):
      parts.append(z["data"]); segs.append(np.full(len(z["data"]), int(z["seg"])))
  if not parts:
    return []
  D = np.concatenate(parts); S = np.concatenate(segs)
  c = {k: D[:, i] for i, k in enumerate(COLS)}
  v = c["v"]; alat = c["yaw"] * v; t = c["t"]
  ev = []

  def add(kind, i, score, note=""):
    ev.append(dict(kind=kind, route=route, t=float(t[i]), seg=int(S[i]), score=float(score), v_mph=round(float(v[i] * MPH)),
                   note=note, lat=float(c["lat_deg"][i]), lon=float(c["lon_deg"][i]), unix=float(c["unix"][i] + t[i])))

  sm = np.convolve(alat, np.ones(5) / 5, mode="same")
  for a_, b_ in runs((np.abs(sm) >= 1.8) & (v > 20 / MPH), 5):
    i = a_ + int(np.argmax(np.abs(sm[a_:b_]))); add("sharp_bend", i, abs(sm[i]), f"{abs(sm[i]):.1f} m/s2")
  for a_, b_ in runs((np.abs(sm) >= 1.2) & (v > 55 / MPH), 5):
    i = a_ + int(np.argmax(np.abs(sm[a_:b_]))); add("hwy_curve", i, abs(sm[i]), f"{abs(sm[i]):.1f} m/s2")
  lobes = runs(np.abs(sm) >= 1.2, 5)
  for (a1, b1), (a2, b2) in zip(lobes, lobes[1:]):
    if np.sign(sm[a1]) != np.sign(sm[a2]) and t[a2] - t[b1 - 1] < 6.0 and v[a2] > 15 / MPH:
      add("s_curve", b1, min(np.abs(sm[a1:b1]).max(), np.abs(sm[a2:b2]).max()))
  lb = (c["lead"] > 0) & (c["a_lead"] <= -1.5) & (c["d_rel"] < 60) & (v > 3)
  for a_, b_ in runs(lb, 5):
    i = a_ + int(np.argmin(c["a_lead"][a_:b_])); add("lead_brake", i, -c["a_lead"][i], f"lead {c['a_lead'][i]:.1f} m/s2 at {c['d_rel'][i]:.0f} m")
  for i in range(10, len(t)):
    if c["lead"][i] and 0 < c["d_rel"][i] < 25 and not c["lead"][i - 10:i].any() and v[i] > 5:
      add("cut_in", i, 25 - c["d_rel"][i], f"appeared at {c['d_rel'][i]:.0f} m")
  for a_, b_ in runs(v < 0.5, 20):
    add("stop_go", a_, 1.0, f"stopped {(b_ - a_) / 10:.0f} s")
  for a_, b_ in runs((np.abs(c["yaw"]) >= 0.25) & (v < 25 / MPH) & (v > 2), 10):
    i = a_ + int(np.argmax(np.abs(c["yaw"][a_:b_]))); add("turn", i, abs(c["yaw"][i]))
  for a_, b_ in runs((c["lp1"] < 0.3) & (c["lp2"] < 0.3) & (v > 25 / MPH), 30):
    add("no_lines", a_ + (b_ - a_) // 2, (b_ - a_) / 10, f"{(b_ - a_) / 10:.0f} s")
  for a_, b_ in runs((c["lat"] > 0) & ((c["steer"] > 0) | (c["brake"] > 0)) & (v > 15 / MPH), 5):
    add("takeover", a_, (b_ - a_) / 10, "brake" if c["brake"][a_:b_].any() else "steer")
  for i in np.flatnonzero(c["mark"] > 0):
    add("flag", i, 10.0)
  # night: one clip per 3 minutes of driving after dark (unix time from GPS)
  good = (c["unix"] > 1e9) & (np.abs(c["lat_deg"]) > 1) & (v > 25 / MPH)
  last = -1e9
  for i in np.flatnonzero(good)[::50]:
    if t[i] - last > 180 and sun_elevation(c["lat_deg"][i], c["lon_deg"][i], c["unix"][i] + t[i]) < -6:
      add("night", i, 1.0); last = t[i]
  # clip bounds; drop clips without room for warm-up inside the drive
  out = []
  for e in ev:
    e["t0"], e["t1"] = e["t"] - PRE, e["t"] + POST
    if e["t0"] >= t[0] and e["t1"] <= t[-1]:
      e["seg0"], e["seg1"] = int(S[np.searchsorted(t, e["t0"])]), int(S[min(np.searchsorted(t, e["t1"]), len(t) - 1)])
      out.append(e)
  return out


if __name__ == "__main__":
  routes = sys.argv[1:]
  paths = [p for r in routes for p in glob.glob(f"/data/logs/{r}--*/rlog.zst")]
  with Pool(16) as pool:
    pool.map(scan, paths, chunksize=1)
  allev = []
  for r in routes:
    allev += find(r)
  fn = f"{ROOT}/scenarios.json"
  old = [e for e in (json.load(open(fn)) if os.path.exists(fn) else []) if e["route"] not in routes]
  json.dump(old + allev, open(fn, "w"), indent=0)
  from collections import Counter
  print(f"{len(allev)} scenario moments in {len(routes)} drives:", dict(Counter(e["kind"] for e in allev)))
