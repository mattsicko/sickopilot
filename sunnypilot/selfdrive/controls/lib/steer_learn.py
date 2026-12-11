"""
LOCAL PATCH (sickopilot, 2026-12-11): learn, after each drive, the bends where steering ran out (full torque, or the
car running wide in its lane) and how well it kept its lane. Used by bendlearnd (on the comma, after parking) and by
the simlab backfill (same code, from full drive logs).

Matt: "look at turns where it ran out of steering torque, analyze those turns and decide if it needs to adjust its
calculated speed on those turns" + "analyze its position within the lane to see how accurately it was driving".

Per drive (steer rows recorded by plannerd's TrackRecorder at 10 Hz, + GPS fixes):
  torque event: steering engaged, > MIN_V, torque output >= OUT_FULL (or the controller's saturated flag) for
                >= TORQUE_MIN_S. Achieved = the highest lateral accel the car actually reached there.
  wide event:   steering engaged, driver not steering, good lane lines, cornering > WIDE_ALAT, car more than WIDE_M
                toward the OUTSIDE of the bend for >= WIDE_MIN_S. Achieved = lateral accel while running wide.
  clear pass:   a later pass through a learned bend, engaged, no event there, cornering >= limit + CLEAR_MARGIN
                -> the limit was too low (bump, wet road, a one-off): older events there stop counting.
  lane report:  how far from the lane centre it drove (typical / worst), in bends how far toward the outside.
Learned limit per bend (events within CLUSTER_M, same direction): LIMIT_FRAC x median achieved of its current
events, clipped to [LIMIT_MIN, LIMIT_MAX]. map_curve plans that bend's speed with min(normal cornering, limit).
"""
import json
import math
import os
import time

import numpy as np

# steer rows: t, |torque output|, saturated, |desired lat accel|, |actual lat accel|, latActive, steeringPressed,
#             lane offset (car right of lane centre +, m), lane width, min lane-line prob, yaw rate (+ right), vEgo
STEER_COLS = 12
M_LAT = 110540.0
M_LON = 111320.0
MIN_V = 7.0               # m/s
OUT_FULL = 0.95
TORQUE_MIN_S = 0.3
MERGE_S = 0.5
WIDE_M = 0.35             # m toward the outside of the bend
WIDE_MIN_S = 1.0
WIDE_ALAT = 1.0           # m/s^2 cornering for a bend to count
WIDE_MIN_OUT = 0.8        # running wide only says "steering ran out" if the torque was working hard too (backfill:
                          # wide at 1.0-1.4 m/s^2 with torque to spare = lane lines widening / misread, not steering)
LANE_PROB = 0.5
LANE_W = (2.5, 4.6)
CLUSTER_M = 25.0
HDG_DEG = 35.0
CLEAR_MARGIN = 0.15
LIMIT_FRAC = 0.92
LIMIT_MIN, LIMIT_MAX = 1.3, 2.6
# how low a bend's limit may go by how many separate drives ran out there (backfill: single 0.4-0.7 s events at
# moderate demand - bumps, turn-in rate - would otherwise cut a bend's speed by a third)
LIMIT_FLOOR_BY_N = {1: 1.9, 2: 1.6}
MAX_EVENT_AGE_D = 120


def _adiff(a, b):
  return abs((a - b + 180.0) % 360.0 - 180.0)


def _runs(mask, t, min_s, merge_s):
  """[(i0, i1)] index runs of mask (gaps shorter than merge_s joined) lasting >= min_s"""
  idx = np.flatnonzero(mask)
  out = []
  if not len(idx):
    return out
  s = p = idx[0]
  for i in idx[1:]:
    if t[i] - t[p] > merge_s:
      out.append((s, p)); s = i
    p = i
  out.append((s, p))
  return [(a, b) for a, b in out if t[b] - t[a] >= min_s]


def _where(gps, t):
  """lat, lon, heading at time t from GPS rows (t, lat, lon, bearing, speed, acc); None if no fix within 2 s"""
  if gps is None or not len(gps):
    return None
  i = int(np.argmin(np.abs(gps[:, 0] - t)))
  if abs(gps[i, 0] - t) > 2.0:
    return None
  return float(gps[i, 1]), float(gps[i, 2]), float(gps[i, 3])


def _outside(st):
  """offset toward the outside of the bend (m): right bend (yaw +) -> outside is left"""
  return -st[:, 7] * np.sign(st[:, 10])


def _good_lanes(st):
  return (st[:, 9] > LANE_PROB) & (st[:, 8] > LANE_W[0]) & (st[:, 8] < LANE_W[1])


def drive_events(steer, gps, route="", wall=None):
  """torque + wide events of one drive"""
  st = np.asarray(steer, dtype=float).reshape(-1, STEER_COLS)
  ev = []
  wall = time.time() if wall is None else wall
  if len(st) < 20:
    return ev
  t = st[:, 0]
  engaged = (st[:, 5] > 0.5) & (st[:, 11] > MIN_V)
  alat = np.abs(st[:, 10] * st[:, 11])
  for a, b in _runs(engaged & ((st[:, 1] >= OUT_FULL) | (st[:, 2] > 0.5)), t, TORQUE_MIN_S, MERGE_S):
    k = a + int(np.argmax(st[a:b + 1, 3]))
    loc = _where(gps, t[k])
    if loc is None:
      continue
    ev.append(dict(kind="torque", route=route, t=float(t[k]), lat=loc[0], lon=loc[1], hdg=loc[2], v=float(st[k, 11]),
                   a_ach=float(np.max(st[a:b + 1, 4])), a_des=float(np.max(st[a:b + 1, 3])), dur=float(t[b] - t[a]),
                   driver=bool(np.any(st[a:b + 1, 6] > 0.5)), wall=wall))
  wide = engaged & (st[:, 6] < 0.5) & _good_lanes(st) & (alat > WIDE_ALAT) & (_outside(st) > WIDE_M)
  for a, b in _runs(wide, t, WIDE_MIN_S, MERGE_S):
    if np.max(st[a:b + 1, 1]) < WIDE_MIN_OUT:
      continue
    k = a + int(np.argmax(_outside(st)[a:b + 1]))
    loc = _where(gps, t[k])
    if loc is None:
      continue
    ev.append(dict(kind="wide", route=route, t=float(t[k]), lat=loc[0], lon=loc[1], hdg=loc[2], v=float(st[k, 11]),
                   a_ach=float(np.max(alat[a:b + 1])), wide_m=float(np.max(_outside(st)[a:b + 1])),
                   dur=float(t[b] - t[a]), driver=False, wall=wall))
  return ev


def lane_report(steer, route=""):
  """how accurately it kept its lane while steering itself (good lane lines, > MIN_V)"""
  st = np.asarray(steer, dtype=float).reshape(-1, STEER_COLS)
  if not len(st):
    return None
  sel = (st[:, 5] > 0.5) & (st[:, 6] < 0.5) & (st[:, 11] > MIN_V) & _good_lanes(st)
  if sel.sum() < 300:      # < 30 s of usable data
    return None
  off = st[sel, 7]
  bend = sel & (np.abs(st[:, 10] * st[:, 11]) > WIDE_ALAT)
  outside = _outside(st)[bend]
  return dict(route=route, t=int(time.time()), minutes=round(sel.sum() / 600.0, 1),
              typical_cm=round(float(np.median(np.abs(off))) * 100), worst_cm=round(float(np.percentile(np.abs(off), 99)) * 100),
              drift_pct=round(float(np.mean(np.abs(off) > 0.3)) * 100, 1),
              bend_minutes=round(bend.sum() / 600.0, 1),
              bend_outside_cm=round(float(np.median(outside)) * 100) if len(outside) else None,
              bend_wide_pct=round(float(np.mean(outside > WIDE_M)) * 100, 1) if len(outside) else None)


def _near(c, lat, lon, hdg, r=CLUSTER_M):
  d = math.hypot((lat - c["lat"]) * M_LAT, (lon - c["lon"]) * M_LON * math.cos(math.radians(lat)))
  return d <= r and _adiff(hdg, c["hdg"]) <= HDG_DEG


def build_limits(events, clears):
  """cluster events -> learned cornering limit per bend. Events older than a clear pass that cornered harder than
  them, or older than MAX_EVENT_AGE_D, don't count."""
  now = time.time()
  evs = sorted([e for e in events if now - e.get("wall", now) < MAX_EVENT_AGE_D * 86400], key=lambda e: e["wall"])
  clusters = []
  for e in evs:
    for c in clusters:
      if _near(c, e["lat"], e["lon"], e["hdg"]):
        c["ev"].append(e)
        break
    else:
      clusters.append(dict(lat=e["lat"], lon=e["lon"], hdg=e["hdg"], ev=[e]))
  out = []
  for c in clusters:
    cl = [x for x in clears if _near(c, x["lat"], x["lon"], x["hdg"])]
    live = [e for e in c["ev"] if not any(x["wall"] > e["wall"] and x["a_ach"] >= e["a_ach"] + CLEAR_MARGIN for x in cl)]
    if not live:
      continue
    a = float(np.median([e["a_ach"] for e in live]))
    n_drives = len(set(e["route"] for e in live))
    floor = LIMIT_FLOOR_BY_N.get(n_drives, LIMIT_MIN)
    out.append(dict(lat=round(float(np.mean([e["lat"] for e in live])), 6), lon=round(float(np.mean([e["lon"] for e in live])), 6),
                    hdg=round(float(live[-1]["hdg"]), 1), limit=round(float(np.clip(a * LIMIT_FRAC, floor, LIMIT_MAX)), 2),
                    n=len(live), drives=n_drives, kinds=sorted(set(e["kind"] for e in live)), last=live[-1]["route"]))
  return out


def drive_clears(steer, gps, limits, events_this_drive, route="", wall=None):
  """passes of this drive through learned bends that cornered clearly harder than the limit without an event"""
  st = np.asarray(steer, dtype=float).reshape(-1, STEER_COLS)
  out = []
  if not len(st) or gps is None or not len(gps) or not limits:
    return out
  engaged = (st[:, 5] > 0.5) & (st[:, 11] > MIN_V)
  alat = np.abs(st[:, 10] * st[:, 11])
  gi = np.clip(np.searchsorted(gps[:, 0], st[:, 0]), 0, len(gps) - 1)
  glat, glon, ghdg = gps[gi, 1], gps[gi, 2], gps[gi, 3]
  for c in limits:
    d = np.hypot((glat - c["lat"]) * M_LAT, (glon - c["lon"]) * M_LON * math.cos(math.radians(c["lat"])))
    hd = np.abs((ghdg - c["hdg"] + 180.0) % 360.0 - 180.0)
    sel = engaged & (d <= CLUSTER_M) & (hd <= HDG_DEG)
    if sel.sum() < 5:
      continue
    if any(_near(c, e["lat"], e["lon"], e["hdg"]) for e in events_this_drive):
      continue
    a = float(np.max(alat[sel]))
    if a >= c["limit"] + CLEAR_MARGIN:
      out.append(dict(route=route, lat=c["lat"], lon=c["lon"], hdg=c["hdg"], a_ach=a, wall=time.time() if wall is None else wall))
  return out


class Store:
  """events/clears/lane reports (JSON) and the learned limits file map_curve reads"""
  def __init__(self, events_path, limits_path, lane_path=None):
    self.events_path, self.limits_path, self.lane_path = events_path, limits_path, lane_path
    self.d = {"events": [], "clears": [], "drives": [], "lane": []}
    if os.path.exists(events_path):
      with open(events_path) as f:
        self.d.update(json.load(f))

  def add_drive(self, route, steer, gps, wall=None):
    """returns (new events, new clears, lane report) - already-processed drives are skipped"""
    if route in self.d["drives"]:
      return [], [], None
    ev = drive_events(steer, gps, route, wall)
    limits = build_limits(self.d["events"], self.d["clears"])
    cl = drive_clears(steer, gps, limits, ev, route, wall)
    rep = lane_report(steer, route)
    self.d["events"] += ev
    self.d["clears"] += cl
    self.d["drives"].append(route)
    if rep is not None:
      self.d["lane"] = (self.d["lane"] + [rep])[-200:]
    return ev, cl, rep

  def save(self):
    limits = build_limits(self.d["events"], self.d["clears"])
    for path, obj in ((self.events_path, self.d), (self.limits_path, {"t": int(time.time()), "limits": limits})):
      os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
      tmp = path + ".tmp"
      with open(tmp, "w") as f:
        json.dump(obj, f)
      os.replace(tmp, path)
    if self.lane_path and self.d["lane"]:
      os.makedirs(os.path.dirname(self.lane_path) or ".", exist_ok=True)
      tmp = self.lane_path + ".tmp"
      with open(tmp, "w") as f:
        json.dump({"last": self.d["lane"][-1], "recent": self.d["lane"][-10:], "bends_limited": len(limits)}, f)
      os.replace(tmp, self.lane_path)
    return limits
