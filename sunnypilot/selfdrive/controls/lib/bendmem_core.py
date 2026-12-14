"""
LOCAL PATCH (sickopilot, 2026-12-04): bend memory core, shared by the comma (bendlearnd, learns after every drive) and
simlab (tools/simlab/bendmem_build.py, rebuilds from full logs for testing). numpy + sqlite only.

track  = one drive (or log segment) reduced to 10 Hz samples: lat, lon, heading, speed, GPS accuracy and |curvature|
         actually driven. Curvature = gyro yaw rate / speed (the true shape of the path); steering-angle curvature is
         the backup where there is no gyro. Samples where GPS heading change, gyro and steering disagree badly
         (GPS glitch / multipath, sensor glitch, wheel slip) are marked not ok.
memory = grid of ~5 m cells x heading (mod 180 deg, 20 deg bins): per cell and drive the max |curvature|; across drives
         the median, plus the number of separate drives that measured the bend within one cell + heading bin.
         Stored in sqlite tiled like roads.sqlite (0.02 deg); blob per tile (zlib):
         N x [int32 lat*1e6, int32 lon*1e6, uint8 heading bin, uint16 |k|*1e5, uint8 drives]
junction turns (2026-12-05): where you TURN at an intersection the drive's path is not the road's shape. Learned as a
         bend, the start/end of the turn (heading still close to the through road's) made the car slow almost to a
         stop at intersections Matt usually turns at, even when going straight. build() now drops every stretch where
         the heading swings > TURN_DEG within ~50 m AND the map shows another road leaving that spot (an
         intersection: you could have gone another way), or your path there is off the mapped roads (driveway, lot).
         Real bends are kept: only the road you came in on and the road you left on, or you stayed on the same road
         class and only lesser roads join (side road off a bend). Kept bends can still make going straight onto that
         lesser road slow; rare, and the map line covers the rest (a false keep costs a near-stop, a false drop doesn't). Needs roads.sqlite (ROADS_DB); without it nothing is dropped.
"""
import math
import os
import sqlite3
import struct
import time
import zlib

import numpy as np

CELL_M = 5.0
HBIN = 20.0
NHB = int(round(180.0 / HBIN))
TILE = 0.02
M_LAT = 110540.0
M_LON = 111320.0
TRACK_VERSION = 2
BUILD_VERSION = 3         # memory build rules (2 = junction turns left out, 2026-12-05; 3 = clean-drive mark + drive ends left out, 2026-12-14)
GPS_HALF_M = 15.0
MIN_V = 5.0              # m/s: slower samples say little about the bend
MAX_ACC = 10.0           # m: GPS accuracy needed
ROADS_DB = os.getenv("ROADS_DB", "/data/nav/roads.sqlite")
TURN_DEG = 30.0          # heading change over TURN_WIN_M that counts as a turn
TURN_WIN_M = 50.0
TURN_EXT_M = 90.0        # the dropped stretch runs over the whole curving part, up to this far from the turn
FAST_TURN_V = 12.5       # m/s (28 mph)
TURN_PAD_M = 25.0        # plus this much either side (straightening out / pulling away after the turn)
TURN_K = 1 / 150.0       # 'still curving' (1/m)
# LOCAL PATCH (2026-12-14, Matt: "slows before my right turn onto a side road", Eastern Union Tpk -> Holcomb Rd):
# drive ba's recording began 29 m from that junction, mid-turn out of Holcomb Rd at 4 m/s; the turn checker only saw
# its second half (Eastern Union both ways = "a real bend") and kept it - R18-37 m cells 33-50 m before the junction
# that (heading stored mod 180) also matched Matt's way home. The ends of every drive (pulling out, starting mid-turn,
# parking) are now left out, and a turn cut off by the start or end of a drive counts as a junction turn.
DRIVE_END_M = 60.0
# LOCAL PATCH (2026-12-14, Matt: "phantom slowdown near 42.6735,-73.5921" NW-bound on Averill Park Rd): ONE drive (d5)
# pulled out of a lot at 42.6764,-73.5963 at 17 mph and merged at a shallow angle (< TURN_DEG, not seen as a turn) ->
# an R86 cell one heading bin off the road's; the lookup (+-1 bin) then braked every straight pass, 61 -> 43 mph.
# Consensus: a cell read by only LONE_MAX drive(s) is dropped where the same spot (+-1 cell, +-1 heading bin) has a
# cell read by >= CONSENSUS_N drives that is at least CONSENSUS_RATIO x gentler.
LONE_MAX = 1
CONSENSUS_N = 3
CONSENSUS_RATIO = 2.0
BRANCH_R_M = (20.0, 35.0)  # count the mapped roads leaving circles of these radii around the turn
BRANCH_MATCH_DEG = 40.0  # a road leaving within this of where you came from / went is that road
BRANCH_MERGE_DEG = 20.0
# LOCAL PATCH (2026-12-14, Matt: "turns already recorded from a previous drive ... no longer need to wait to drive a
# curve three times"). Leave-one-drive-out on 7095 readings of bends recorded 4+ times (simlab /opt/f9/cur/onepass.py):
# ONE drive with GPS accuracy < CLEAN_ACC and speed >= CLEAN_V reads the bend within -15%..+16% (80%), > 35% too gentle
# 4.1% (all single drives 4.8%; GPS 3-10 m or < 12 m/s: 13-15%). Such a cell gets the clean mark: the high bit of the
# stored drive count (drives = n & 0x7f, clean = n >> 7).
CLEAN_ACC = 3.0          # m
CLEAN_V = 12.0           # m/s (27 mph)
ROW = np.dtype([("lat", "<i4"), ("lon", "<i4"), ("h", "u1"), ("k", "<u2"), ("n", "u1")])


def make_track(gps, ctl, gyro):
  """gps: N x (t, lat, lon, bearing_deg, speed, h_accuracy) fixes only; ctl: M x (t, |curvature| controls, vEgo,
  steeringPressed) at ~10 Hz; gyro: K x (t, yaw rate z) or empty. Times in seconds on one clock. -> track dict or None"""
  if len(gps) < 10 or len(ctl) < 10:
    return None
  g = np.asarray(gps, dtype=float)
  c = np.asarray(ctl, dtype=float)
  c = c[(c[:, 0] >= g[0, 0]) & (c[:, 0] <= g[-1, 0])]
  if not len(c):
    return None
  hd = np.unwrap(np.radians(g[:, 3]))
  t = c[:, 0]
  v = c[:, 2]
  k_steer = np.abs(c[:, 1])
  if gyro is not None and len(gyro) > 20:
    y = np.asarray(gyro, dtype=float)
    k_gyro = np.abs(np.interp(t, y[:, 0], y[:, 1])) / np.maximum(v, 1.0)
    has_gyro = (t >= y[0, 0]) & (t <= y[-1, 0])
  else:
    k_gyro = np.full_like(t, np.nan)
    has_gyro = np.zeros(len(t), dtype=bool)
  k = np.where(has_gyro, k_gyro, k_steer)
  # GPS cross-check: heading change per metre over +-15 m of travel
  s = np.concatenate([[0], np.cumsum(np.diff(g[:, 0]) * g[1:, 4])])
  s_t = np.interp(t, g[:, 0], s)
  hd_t = np.interp(t, g[:, 0], hd)
  k_gps = np.abs(np.interp(s_t + GPS_HALF_M, s_t, hd_t) - np.interp(s_t - GPS_HALF_M, s_t, hd_t)) / (2 * GPS_HALF_M)
  big = np.maximum(k, k_gps)
  gps_bad = (big > 1 / 400) & (np.abs(k - k_gps) > 0.5 * big + 0.002)
  # steering and gyro wildly apart (sensor glitch / wheel slip): don't trust either
  with np.errstate(invalid="ignore"):
    sens_bad = has_gyro & (np.maximum(k_gyro, k_steer) > 1 / 400) & \
               (np.abs(k_gyro - k_steer) > 0.4 * np.maximum(k_gyro, k_steer) + 0.002)
  ok = ~(gps_bad | sens_bad)
  return dict(t=t, lat=np.interp(t, g[:, 0], g[:, 1]), lon=np.interp(t, g[:, 0], g[:, 2]),
              hdg=np.degrees(hd_t) % 360, acc=np.interp(t, g[:, 0], g[:, 5]),
              k=k, k_steer=k_steer, k_gyro=k_gyro, k_gps=k_gps, ok=ok, v=v, pressed=c[:, 3],
              version=np.array([TRACK_VERSION]))


class RoadLines:
  """Read-only access to roads.sqlite: road segments (class, lat/lon ends) near a point."""
  DRIVABLE = {0, 1, 2, 3, 4, 5, 6}

  def __init__(self, path=ROADS_DB):
    self.db = sqlite3.connect(f"file:{path}?mode=ro", uri=True) if path and os.path.exists(path) else None
    self.cache = {}

  def _tile(self, key):
    if key not in self.cache:
      if len(self.cache) > 64:
        self.cache.clear()
      segs = []
      row = self.db.execute("SELECT d FROM t WHERE k=?", (key,)).fetchone() if self.db is not None else None
      if row:
        b = zlib.decompress(row[0])
        i = 0
        while i < len(b):
          c, n = struct.unpack_from("<BH", b, i)
          i += 3
          if c in self.DRIVABLE and n >= 2:
            pts = np.frombuffer(b, dtype="<i4", count=2 * n, offset=i).reshape(n, 2) / 1e6
            segs.append(np.column_stack([np.full(n - 1, c), pts[:-1], pts[1:]]))
          i += 8 * n
      self.cache[key] = np.concatenate(segs) if segs else np.zeros((0, 5))
    return self.cache[key]

  def near(self, lat, lon, r_m):
    """segments within the tiles around (lat, lon): N x (class, lat1, lon1, lat2, lon2)"""
    dlat, dlon = r_m / M_LAT, r_m / (M_LON * max(0.2, np.cos(np.radians(lat))))
    out = [self._tile((i << 16) | j)
           for i in range(int((lat - dlat + 90) / TILE), int((lat + dlat + 90) / TILE) + 1)
           for j in range(int((lon - dlon + 180) / TILE), int((lon + dlon + 180) / TILE) + 1)]
    return np.concatenate(out)


def _branches(segs, clat, clon, r_m):
  """[(bearing rad clockwise from north, road class)] where mapped roads leave a circle of radius r_m around
  (clat, clon); crossings within BRANCH_MERGE_DEG are one branch (its most important class)"""
  if not len(segs):
    return []
  mlon = M_LON * np.cos(np.radians(clat))
  ax, ay = (segs[:, 2] - clon) * mlon, (segs[:, 1] - clat) * M_LAT
  dx, dy = (segs[:, 4] - clon) * mlon - ax, (segs[:, 3] - clat) * M_LAT - ay
  A = dx * dx + dy * dy
  B = 2 * (ax * dx + ay * dy)
  C = ax * ax + ay * ay - r_m * r_m
  disc = B * B - 4 * A * C
  brg, cls = [], []
  for sign in (-1.0, 1.0):
    with np.errstate(invalid="ignore", divide="ignore"):
      t = (-B + sign * np.sqrt(disc)) / (2 * A)
    ok = (disc >= 0) & (A > 1e-6) & (t >= 0) & (t <= 1)
    brg.extend(np.arctan2(ax[ok] + t[ok] * dx[ok], ay[ok] + t[ok] * dy[ok]))
    cls.extend(segs[ok, 0])
  if not brg:
    return []
  o = np.argsort(np.mod(brg, 2 * np.pi))
  b, c = np.mod(np.asarray(brg), 2 * np.pi)[o], np.asarray(cls)[o]
  tol = np.radians(BRANCH_MERGE_DEG)
  out = [[0]]
  for i in range(1, len(b)):
    if b[i] - b[out[-1][-1]] < tol:
      out[-1].append(i)
    else:
      out.append([i])
  if len(out) > 1 and (b[out[0][0]] + 2 * np.pi) - b[out[-1][-1]] < tol:
    out[0] = out.pop() + out[0]
  return [(float(np.angle(np.mean(np.exp(1j * b[g])))) % (2 * np.pi), int(c[g].min())) for g in out]


def _adiff(a, b):
  return abs((a - b + np.pi) % (2 * np.pi) - np.pi)


def junction_turns(lat, lon, hdg, v, roads, info=None):
  """One drive's samples (in driving order) -> bool mask of samples inside a turn at an intersection.
  info: optional list, gets one dict per turn looked at (for tests / review)."""
  mask = np.zeros(len(lat), dtype=bool)
  if roads is None or roads.db is None or len(lat) < 20:
    return mask
  lat0, lon0 = float(np.mean(lat)), float(np.mean(lon))
  mlon = M_LON * np.cos(np.radians(lat0))
  x, y = (lon - lon0) * mlon, (lat - lat0) * M_LAT
  step = np.hypot(np.diff(x), np.diff(y))
  step[step > 50] = 0                    # gaps between log segments / GPS jumps
  s = np.r_[0, np.cumsum(step)]
  mv = np.r_[True, np.diff(s) > 0.01] & (v > 1.0)
  if mv.sum() < 20:
    return mask
  mask |= (s < s[mv][0] + DRIVE_END_M) | (s > s[mv][-1] - DRIVE_END_M)   # ends of the drive
  sm, hm = s[mv], np.unwrap(np.radians(hdg[mv]))
  sm, iu = np.unique(sm, return_index=True)
  hm = hm[iu]
  g = np.arange(sm[0], sm[-1], 2.0)      # 2 m grid
  if len(g) < 30:
    return mask
  H = np.interp(g, sm, hm)
  half = TURN_WIN_M / 2

  def at(arr, q):
    return np.interp(q, g, arr)
  turn = at(H, g + half) - at(H, g - half)
  cand = np.abs(turn) > np.radians(TURN_DEG)
  edges = np.flatnonzero(np.diff(np.r_[0, cand.astype(int), 0]))
  for a, b in zip(edges[::2], edges[1::2]):
    ia = a + int(np.argmax(np.abs(turn[a:b])))
    sa = g[ia]
    # near the drive start/end the before/after headings clamp to the ends (pulling out of / into a driveway); a parked
    # GPS heading can fake a turn there, which at worst drops a few metres of memory
    hb = float(np.mean(at(H, np.arange(sa - 55, sa - 30, 2.0))))   # heading before / after the turn
    ha = float(np.mean(at(H, np.arange(sa + 30, sa + 55, 2.0))))
    cx, cy = at(np.interp(g, s, x), sa), at(np.interp(g, s, y), sa)
    plat, plon = lat0 + cy / M_LAT, lon0 + cx / mlon
    segs = roads.near(plat, plon, 150.0)
    gx, gy = np.interp(g, s, x), np.interp(g, s, y)
    rad = np.hypot(gx - cx, gy - cy)
    near = (s >= sa - half) & (s <= sa + half)
    v_turn = float(np.min(v[near])) if near.any() else 0.0
    verdicts = []
    for r in BRANCH_R_M:
      # where your own path crossed this circle (in / out), as bearings from the turn; ends of the drive: headings
      bi = np.flatnonzero((g < sa) & (rad >= r))
      ai = np.flatnonzero((g > sa) & (rad >= r))
      arrive = math.atan2(gx[bi[-1]] - cx, gy[bi[-1]] - cy) % (2 * np.pi) if len(bi) else (hb + np.pi) % (2 * np.pi)
      leave = math.atan2(gx[ai[0]] - cx, gy[ai[0]] - cy) % (2 * np.pi) if len(ai) else ha % (2 * np.pi)
      rest = _branches(segs, plat, plon, r)
      n_br = len(rest)
      found = []
      for want in (arrive, leave):          # the road you came in on / left on: nearest branch each, one-to-one
        dd = [_adiff(v, want) for v, _ in rest]
        found.append(rest.pop(int(np.argmin(dd))) if dd and min(dd) < np.radians(BRANCH_MATCH_DEG) else None)
      c_in, c_out = (f[1] if f else 99 for f in found)
      c_x = min((c for _, c in rest), default=99)
      # you stayed on the main road through a bend and only lesser roads join there: a real bend
      # ...or only roads of the same class and you took it fast (ramp splits, forks you follow at speed)
      main_bend = found[0] is not None and found[1] is not None and c_in == c_out and \
                  (c_x > c_out or (c_x == c_out and v_turn >= FAST_TURN_V))
      verdicts.append((n_br, c_in, c_out, c_x, len(rest), main_bend))
    # another way to go at the turn (intersection) that isn't a lesser side road off a bend you followed, or your path
    # left / joined the mapped roads (driveway, lot)
    jt = any(not mb and (e > 0 or ci == 99 or co == 99) for _, ci, co, _, e, mb in verdicts)   # either radius
    jt = jt or sa - half < g[0] + 10.0 or sa + half > g[-1] - 10.0   # turn cut off by the start / end of the drive
    # stretch to drop: from where the heading leaves the entry heading to where it settles on the exit heading
    # ...and on over any curving next to it (a two-part turn, slowing into a lot), at most TURN_EXT_M each way
    kg = np.abs(np.gradient(H, g))
    lo_, hi_ = ia, ia
    while lo_ > 0 and g[lo_] > sa - TURN_EXT_M and (abs(H[lo_] - hb) > np.radians(8) or kg[max(0, lo_ - 5):lo_ + 1].max() > TURN_K):
      lo_ -= 1
    while hi_ < len(g) - 1 and g[hi_] < sa + TURN_EXT_M and (abs(H[hi_] - ha) > np.radians(8) or kg[hi_:hi_ + 6].max() > TURN_K):
      hi_ += 1
    s0, s1 = g[lo_] - TURN_PAD_M, g[hi_] + TURN_PAD_M
    if info is not None:
      info.append(dict(lat=plat, lon=plon, turn=float(np.degrees(ha - hb)), branches=verdicts, junction=bool(jt), s0=float(s0), s1=float(s1),
                       v=float(np.min(v[(s >= s0) & (s <= s1)])) if ((s >= s0) & (s <= s1)).any() else 0.0))
    if jt:
      mask |= (s >= s0) & (s <= s1)
  return mask


# cell keys packed into one int64: ci, cj (offset 2^24, 25 bits each), heading bin (4 bits)
_OFF = 1 << 24


def _pack(ci, cj, hb):
  return ((ci + _OFF) << 29) | ((cj + _OFF) << 4) | hb


def _unpack(key):
  return (key >> 29) - _OFF, ((key >> 4) & ((1 << 25) - 1)) - _OFF, key & 15


def drop_junction_turns(tracks, roads=None, info=None):
  """tracks: list of (drive_id, track dict). Adds d["jt"] (bool per sample, True = turn at an intersection), looking
  at each drive as a whole (its log segments joined in time order, else in the given order)."""
  roads = RoadLines() if roads is None else roads
  by = {}
  for i, (drive, d) in enumerate(tracks):
    if "lat" in d and len(d["lat"]):
      by.setdefault(drive, []).append(i)
  for drive, idx in by.items():
    ds = [tracks[i][1] for i in idx]
    if all("t" in d and len(d["t"]) for d in ds):
      o = np.argsort([float(d["t"][0]) for d in ds], kind="stable")
      ds, idx = [ds[j] for j in o], [idx[j] for j in o]
    cat = {k: np.concatenate([np.asarray(d[k], dtype=float) for d in ds]) for k in ("lat", "lon", "hdg", "v")}
    m = junction_turns(cat["lat"], cat["lon"], cat["hdg"], cat["v"], roads, info)
    pos = 0
    for d in ds:
      n = len(d["lat"])
      d["jt"] = m[pos:pos + n]
      pos += n
  return tracks


def build(tracks, roads=None, info=None):
  """tracks: iterable of (drive_id, track dict); several dicts may share a drive (log segments).
  Turns at intersections are left out (drop_junction_turns; roads=False skips that).
  -> (lat, lon, hbin, k_median, drives) arrays, one entry per cell"""
  tracks = list(tracks)
  if roads is not False:
    drop_junction_turns(tracks, roads, info)
  keys, vals, drv, cln = [], [], [], []
  ids = {}
  for drive, d in tracks:
    if "lat" not in d or not len(d["lat"]):
      continue
    sel = (d["v"] > MIN_V) & (d["acc"] < MAX_ACC)
    if "ok" in d:
      sel &= d["ok"].astype(bool)
    if "jt" in d:
      sel &= ~d["jt"].astype(bool)
    if not sel.any():
      continue
    lat, lon, hdg, k = d["lat"][sel], d["lon"][sel], d["hdg"][sel], d["k"][sel]
    cln.append((d["acc"][sel] < CLEAN_ACC) & (d["v"][sel] >= CLEAN_V))
    ci = np.round(lat * M_LAT / CELL_M).astype(np.int64)
    cj = np.round(lon * (M_LON * np.cos(np.radians(lat))) / CELL_M).astype(np.int64)
    hb = ((hdg % 180.0) // HBIN).astype(np.int64)
    keys.append(_pack(ci, cj, hb))
    vals.append(np.asarray(k, dtype=float))
    drv.append(np.full(len(k), ids.setdefault(drive, len(ids)), dtype=np.int64))
  if not keys:
    return tuple(np.zeros(0) for _ in range(6))
  key, val, dr, cl = np.concatenate(keys), np.concatenate(vals), np.concatenate(drv), np.concatenate(cln)
  # 1) per cell and drive: max |k| (and whether that reading was clean)
  o = np.lexsort((val, dr, key))
  key, val, dr, cl = key[o], val[o], dr[o], cl[o]
  last = np.r_[(key[1:] != key[:-1]) | (dr[1:] != dr[:-1]), True]
  key, val, dr, cl = key[last], val[last], dr[last], cl[last]   # sorted by key; val = max per (cell, drive)
  # 2) per cell: median across drives; clean if any drive read it cleanly
  o = np.lexsort((val, key))
  key, val, dr, cl = key[o], val[o], dr[o], cl[o]
  start = np.r_[0, np.flatnonzero(key[1:] != key[:-1]) + 1]
  n = np.diff(np.r_[start, len(key)])
  med = 0.5 * (val[start + (n - 1) // 2] + val[start + n // 2])
  clean = np.maximum.reduceat(cl.astype(np.uint8), start).astype(bool)
  # 2b) consensus: lone readings that the well-driven cells around them contradict (see LONE_MAX)
  cells0 = key[start]
  lone = n <= LONE_MAX
  if lone.any():
    ci0, cj0, hb0 = _unpack(cells0)
    well = n >= CONSENSUS_N
    wk, wmed = cells0[well], med[well]
    o_w = np.argsort(wk); wk, wmed = wk[o_w], wmed[o_w]
    gentlest = np.full(len(cells0), np.inf)
    li = np.flatnonzero(lone)
    for da in (-1, 0, 1):
      for db in (-1, 0, 1):
        for dh in (-1, 0, 1):
          q = _pack(ci0[li] + da, cj0[li] + db, (hb0[li] + dh) % NHB)
          j = np.clip(np.searchsorted(wk, q), 0, max(len(wk) - 1, 0))
          hit = (wk[j] == q) if len(wk) else np.zeros(len(q), dtype=bool)
          gentlest[li[hit]] = np.minimum(gentlest[li[hit]], wmed[j[hit]])
    drop = lone & (med > CONSENSUS_RATIO * gentlest)
    if drop.any():
      keepc = ~drop
      # rebuild the per-(cell, drive) arrays without the dropped cells
      cell_of = np.repeat(np.arange(len(cells0)), n)
      sel = keepc[cell_of]
      key, val, dr = key[sel], val[sel], dr[sel]
      med, clean, n = med[keepc], clean[keepc], n[keepc]
      start = np.r_[0, np.flatnonzero(key[1:] != key[:-1]) + 1] if len(key) else np.zeros(0, dtype=int)
  cells = key[start]
  # 3) separate drives within +-1 cell and +-1 heading bin
  ci, cj, hb = _unpack(key)
  sk, sd = [], []
  for da in (-1, 0, 1):
    for db in (-1, 0, 1):
      for dh in (-1, 0, 1):
        sk.append(_pack(ci + da, cj + db, (hb + dh) % NHB))
        sd.append(dr)
  sk, sd = np.concatenate(sk), np.concatenate(sd)
  o = np.lexsort((sd, sk))
  sk, sd = sk[o], sd[o]
  first = np.r_[True, (sk[1:] != sk[:-1]) | (sd[1:] != sd[:-1])]   # one entry per (cell, drive)
  pk, pc = np.unique(sk[first], return_counts=True)
  idx = np.clip(np.searchsorted(pk, cells), 0, len(pk) - 1)
  drives = np.where(pk[idx] == cells, pc[idx], 0)
  ci, cj, hb = _unpack(cells)
  lat = ci * CELL_M / M_LAT
  lon = cj * CELL_M / (M_LON * np.cos(np.radians(lat)))
  return lat, lon, hb, med, drives, clean


def write(cells, out_path):
  """cells from build() -> sqlite at out_path (atomic: tmp + rename). Returns number of tiles."""
  lat, lon, hb, k, n = cells[:5]
  clean = cells[5] if len(cells) > 5 else np.zeros(len(lat), dtype=bool)
  rows = np.zeros(len(lat), dtype=ROW)
  rows["lat"] = np.round(lat * 1e6).astype(np.int32)
  rows["lon"] = np.round(lon * 1e6).astype(np.int32)
  rows["h"] = hb
  rows["k"] = np.minimum(np.round(k * 1e5), 65535).astype(np.uint16)
  rows["n"] = np.minimum(n, 127) | np.where(clean, 128, 0)   # high bit = clean-drive mark (BUILD_VERSION 3)
  tk = (((lat + 90) / TILE).astype(np.int64) << 16) | ((lon + 180) / TILE).astype(np.int64)
  o = np.argsort(tk, kind="stable")
  tk, rows = tk[o], rows[o]
  start = np.r_[0, np.flatnonzero(tk[1:] != tk[:-1]) + 1] if len(tk) else np.zeros(0, dtype=int)
  tmp = out_path + ".tmp"
  if os.path.exists(tmp):
    os.remove(tmp)
  db = sqlite3.connect(tmp)
  db.execute("CREATE TABLE t(k INTEGER PRIMARY KEY, d BLOB)")
  db.execute("CREATE TABLE meta(key TEXT PRIMARY KEY, value TEXT)")
  for a, b in zip(start, np.r_[start[1:], len(tk)]):
    db.execute("INSERT INTO t VALUES (?, ?)", (int(tk[a]), zlib.compress(rows[a:b].tobytes(), 9)))
  db.execute("INSERT INTO meta VALUES ('built', ?)", (str(time.time()),))
  db.execute("INSERT INTO meta VALUES ('cells', ?)", (str(len(lat)),))
  db.execute("INSERT INTO meta VALUES ('build', ?)", (str(BUILD_VERSION),))
  db.commit()
  db.close()
  with open(tmp, "rb") as f:
    os.fsync(f.fileno())
  os.replace(tmp, out_path)
  return len(start)


def build_version(path):
  """build rules version a memory file was made with (1 = before versions were stored)"""
  db = sqlite3.connect(f"file:{path}?mode=ro", uri=True)
  try:
    row = db.execute("SELECT value FROM meta WHERE key='build'").fetchone()
  except sqlite3.Error:
    row = None
  finally:
    db.close()
  return int(row[0]) if row else 1


def read_cells(path):
  """all cells of a memory file -> structured array (lat, lon, h, k, n raw ints)"""
  db = sqlite3.connect(f"file:{path}?mode=ro", uri=True)
  try:
    parts = [np.frombuffer(zlib.decompress(b), dtype=ROW) for (b,) in db.execute("SELECT d FROM t")]
  finally:
    db.close()
  return np.concatenate(parts) if parts else np.zeros(0, dtype=ROW)
