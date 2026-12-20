"""
LOCAL PATCH (sickopilot, 2026-12-04): road shape ahead from the offline road-lines file (no names, no routing).

Data: /data/nav/roads.sqlite (0.02 deg tiles; per polyline: class byte, point count, int32 lat/lon * 1e6).
Given a GPS fix (lat, lon, bearing), snap to the road being driven (close + same direction, sticky to the last match),
then walk along it for up to HORIZON_M: at the end of a polyline continue on the connecting polyline that bends least
(i.e. assume you stay on the road). Returns distances ahead and curvature (1/m) along that path.

Pure python + numpy; a few ms per update. Everything here is advisory input for the curve-speed controller.
"""
import math
import os
import sqlite3
import struct
import time
import zlib
from collections import OrderedDict

import numpy as np

ROADS_DB = os.getenv("ROADS_DB", "/data/nav/roads.sqlite")
BENDMEM_DB = os.getenv("BENDMEM_DB", "/data/nav/bendmem.sqlite")   # built on simlab from your own drives (commasync)
TILE = 0.02
M_LAT = 110540.0
M_LON = 111320.0
DRIVABLE = {0, 1, 2, 3, 4, 5, 6}
HIGHWAY = {0, 1}        # motorway, trunk (class 6 = ramps/links)
LINK = 6
SNAP_MAX_M = 25.0
SNAP_HEADING_DEG = 40.0
JOIN_M = 4.0                 # polyline ends closer than this are connected
TRACED_SPACING_M = 6.0       # lines with points closer than this (median) are LiDAR-traced (2026-12-15)
# LOCAL PATCH (2026-12-20, Matt: slowed for exits / side roads he had turned onto before while going straight): a
# remembered bend only counts where the road ahead turns too. A real bend turns the road by about the same angle on the
# map however badly it is drawn; a turn you made off this road (exit ramp, side street) shows in the memory cells next to
# the road but the road itself goes straight. Over +-MEM_CHECK_M the memory's total turn must be matched by at least
# MEM_CHECK_RATIO of the map's (over a wider +-MEM_CHECK_MAP_M, drawing offsets), else the map is used there.
MEM_MAP_CHECK = os.getenv("SP_MEM_MAP_CHECK", "1") == "1"
MEM_CHECK_M, MEM_CHECK_MAP_M = 60.0, 90.0
MEM_CHECK_MIN_RAD = float(os.getenv("SP_MEM_CHECK_MIN_RAD", "0.10"))
MEM_CHECK_RATIO = float(os.getenv("SP_MEM_CHECK_RATIO", "0.4"))
# highway forks: follow the branch that keeps the road's direction (Matt disengages to take an exit)
HWY_FORK_CHORD_M = 150.0
STEP_M = 5.0
SMOOTH_M = 30.0              # curvature smoothing window (tuned on drive logs)


class _Tiles:
  def __init__(self, path=ROADS_DB, cap=48):
    self.db = sqlite3.connect(f"file:{path}?mode=ro", uri=True, check_same_thread=False) if os.path.exists(path) else None
    self.cache: OrderedDict = OrderedDict()
    self.cap = cap

  def tile(self, key):
    if key in self.cache:
      self.cache.move_to_end(key)
      return self.cache[key]
    out = []
    if self.db is not None:
      row = self.db.execute("SELECT d FROM t WHERE k=?", (key,)).fetchone()
      if row:
        b = zlib.decompress(row[0]); i = 0
        while i < len(b):
          c, n = struct.unpack_from("<BH", b, i); i += 3
          if c in DRIVABLE and n >= 2:
            out.append((c, np.frombuffer(b, dtype="<i4", count=2 * n, offset=i).reshape(n, 2).astype(np.float64) / 1e6))
          i += 8 * n
    self.cache[key] = out
    if len(self.cache) > self.cap:
      self.cache.popitem(last=False)
    return out

  def around(self, lat, lon, radius_m):
    dlat = radius_m / M_LAT
    dlon = radius_m / (M_LON * max(0.2, math.cos(math.radians(lat))))
    i0, i1 = int((lat - dlat + 90) / TILE), int((lat + dlat + 90) / TILE)
    j0, j1 = int((lon - dlon + 180) / TILE), int((lon + dlon + 180) / TILE)
    out = []
    for i in range(i0, i1 + 1):
      for j in range(j0, j1 + 1):
        out.extend(self.tile((i << 16) | j))
    return out


STEER_LIMITS = os.getenv("SP_STEER_LIMITS", "/data/nav/steer_limits.json")


class SteerLimits:
  """LOCAL PATCH (2026-12-11): bends where steering ran out (steer_learn, written by bendlearnd after each drive):
  per-bend cornering limit (m/s^2). lookup() -> limit at each path point (inf where none). Reloads on file change."""
  RADIUS_M = 30.0
  HDG_DEG = 35.0
  RELOAD_S = 30.0

  def __init__(self, path=STEER_LIMITS):
    self.path = path
    self._mtime = None
    self._checked = -1e9
    self.items = np.zeros((0, 4))   # lat, lon, hdg, limit

  def maybe_reload(self, now):
    if now - self._checked < self.RELOAD_S:
      return
    self._checked = now
    try:
      mt = os.path.getmtime(self.path)
    except OSError:
      self.items, self._mtime = np.zeros((0, 4)), None
      return
    if mt != self._mtime:
      try:
        import json
        with open(self.path) as f:
          lim = json.load(f).get("limits", [])
        self.items = np.array([(c["lat"], c["lon"], c["hdg"], c["limit"]) for c in lim], dtype=float).reshape(-1, 4)
        self._mtime = mt
      except Exception:
        pass

  def lookup(self, lats, lons, bearings_deg):
    out = np.full(len(lats), np.inf)
    if not len(self.items) or not len(lats):
      return out
    clat = math.cos(math.radians(float(lats[0])))
    for la, lo, hd, lim in self.items:
      d = np.hypot((lats - la) * M_LAT, (lons - lo) * M_LON * clat)
      near = d <= self.RADIUS_M
      if not near.any():
        continue
      hdiff = np.abs((bearings_deg - hd + 180.0) % 360.0 - 180.0)
      sel = near & (hdiff <= self.HDG_DEG)
      out[sel] = np.minimum(out[sel], lim)
    return out


class BendMemory:
  """Learned |curvature| of roads you have driven (5 m cells x heading mod 180 in 20 deg bins, median over passes).
  Same tiling as roads.sqlite. Reopens by itself when the file is replaced (checked every RELOAD_S)."""
  CELL_M, HBIN, NHB = 5.0, 20.0, 9
  RADIUS_M = 9.0
  RELOAD_S = 30.0

  def __init__(self, path=BENDMEM_DB, cap=48):
    self.path = path
    self.cap = cap
    self._mtime = None
    self._checked = 0.0
    self.db = None
    self.cache: OrderedDict = OrderedDict()
    self._open()

  def _open(self):
    try:
      mt = os.path.getmtime(self.path)
    except OSError:
      self.db, self._mtime = None, None
      return
    if mt != self._mtime:
      self.db = sqlite3.connect(f"file:{self.path}?mode=ro", uri=True, check_same_thread=False)
      self._mtime = mt
      self.cache.clear()

  def maybe_reload(self, now):
    if now - self._checked > self.RELOAD_S:
      self._checked = now
      self._open()

  @property
  def available(self):
    return self.db is not None

  def _tile(self, key):
    if key in self.cache:
      self.cache.move_to_end(key)
      return self.cache[key]
    cells = {}
    if self.db is not None:
      row = self.db.execute("SELECT d FROM t WHERE k=?", (key,)).fetchone()
      if row:
        b = zlib.decompress(row[0])
        arr = np.frombuffer(b, dtype=np.dtype([("lat", "<i4"), ("lon", "<i4"), ("h", "u1"), ("k", "<u2"), ("n", "u1")]))
        lat = arr["lat"] / 1e6
        lon = arr["lon"] / 1e6
        ci = np.round(lat * M_LAT / self.CELL_M).astype(np.int64)
        cj = np.round(lon * (M_LON * np.cos(np.radians(lat))) / self.CELL_M).astype(np.int64)
        for a, b_, h, k, la, lo, n in zip(ci, cj, arr["h"], arr["k"], lat, lon, arr["n"]):
          cells.setdefault((int(a), int(b_)), []).append((int(h), k / 1e5, float(la), float(lo), int(n)))
    self.cache[key] = cells
    if len(self.cache) > self.cap:
      self.cache.popitem(last=False)
    return cells

  def _tile_arr(self, key):
    """LOCAL PATCH (2026-12-14): one tile's cells as arrays for the vectorised lookup: grid key (5 m cell, as _tile),
    lat, lon, heading bin, k, drives, clean."""
    ak = ("arr", key)
    if ak in self.cache:
      self.cache.move_to_end(ak)
      return self.cache[ak]
    arr = None
    if self.db is not None:
      row = self.db.execute("SELECT d FROM t WHERE k=?", (key,)).fetchone()
      if row:
        a = np.frombuffer(zlib.decompress(row[0]), dtype=np.dtype([("lat", "<i4"), ("lon", "<i4"), ("h", "u1"), ("k", "<u2"), ("n", "u1")]))
        lat, lon = a["lat"] / 1e6, a["lon"] / 1e6
        ci = np.round(lat * M_LAT / self.CELL_M).astype(np.int64)
        cj = np.round(lon * (M_LON * np.cos(np.radians(lat))) / self.CELL_M).astype(np.int64)
        arr = (self._gkey(ci, cj), lat, lon, a["h"].astype(np.int16), a["k"] / 1e5, (a["n"] & 0x7f).astype(np.int32), (a["n"] & 0x80) > 0)
    self.cache[ak] = arr
    if len(self.cache) > self.cap:
      self.cache.popitem(last=False)
    return arr

  @staticmethod
  def _gkey(ci, cj):
    return ci * (1 << 22) + (cj + (1 << 21))

  def lookup(self, lats, lons, bearings_deg, with_passes=False):
    """|curvature| remembered at each point (NaN where that road was never driven in that direction): the sharpest
    cell within RADIUS_M and +-1 heading bin among the 5x5 grid cells around the point. with_passes: also return how
    many separate drives that reading comes from (0 where none). self.last_clean: per point, the reading has the
    clean-drive mark (BUILD_VERSION 3).
    LOCAL PATCH (2026-12-14): vectorised (same cells and rules as lookup_slow, plus cells across a tile edge). The
    per-cell Python loop took 20-60 ms per call on sdr (~3x that on the comma) on well-recorded roads, in the planner
    process every 0.5 s - drives e8/e9 'communication issue' (plannerd late: longitudinalPlan 18 Hz)."""
    n_pts = len(lats)
    out = np.full(n_pts, np.nan)
    passes = np.zeros(n_pts, dtype=np.int32)
    clean = np.zeros(n_pts, dtype=bool)
    self.last_clean = clean
    if self.db is None or n_pts == 0:
      return (out, passes) if with_passes else out
    lats = np.asarray(lats, dtype=float); lons = np.asarray(lons, dtype=float)
    hb = ((np.asarray(bearings_deg, dtype=float) % 180.0) // self.HBIN).astype(np.int16)
    m_lon = M_LON * np.cos(np.radians(lats))
    pad_lat, pad_lon = 12.0 / M_LAT, 12.0 / float(np.min(m_lon))
    keys = set()
    for dla in (-pad_lat, 0.0, pad_lat):
      for dlo in (-pad_lon, 0.0, pad_lon):
        keys.update(((((lats + dla + 90) / TILE).astype(np.int64) << 16) | ((lons + dlo + 180) / TILE).astype(np.int64)).tolist())
    parts = [a for a in (self._tile_arr(k) for k in sorted(keys)) if a is not None]
    if not parts:
      return (out, passes) if with_passes else out
    gk, clat, clon, ch, ck, cn, cc = (np.concatenate([p_[i] for p_ in parts]) for i in range(7))
    o = np.argsort(gk, kind="stable")
    gk, clat, clon, ch, ck, cn, cc = gk[o], clat[o], clon[o], ch[o], ck[o], cn[o], cc[o]
    uk, st, cnt = np.unique(gk, return_index=True, return_counts=True)
    ci = np.round(lats * M_LAT / self.CELL_M).astype(np.int64)
    cj = np.round(lons * m_lon / self.CELL_M).astype(np.int64)
    d = np.arange(-2, 3)
    q = self._gkey((ci[:, None] + np.repeat(d, 5)[None, :]), (cj[:, None] + np.tile(d, 5)[None, :]))   # P x 25
    pos = np.clip(np.searchsorted(uk, q), 0, len(uk) - 1)
    found = uk[pos] == q
    best_k = np.full(n_pts, -1.0); best_e = np.zeros(n_pts, dtype=np.int64)
    for j in range(int(cnt.max())):
      valid = found & (j < cnt[pos])
      e = np.where(valid, st[pos] + j, 0)
      dh = (ch[e] - hb[:, None]) % self.NHB
      dy = (clat[e] - lats[:, None]) * M_LAT
      dx = (clon[e] - lons[:, None]) * m_lon[:, None]
      ok = valid & (np.minimum(dh, self.NHB - dh) <= 1) & (dx * dx + dy * dy <= self.RADIUS_M ** 2)
      kk = np.where(ok, ck[e], -1.0)
      jj = np.argmax(kk, axis=1); kj = kk[np.arange(n_pts), jj]
      better = kj > best_k
      best_k = np.where(better, kj, best_k); best_e = np.where(better, e[np.arange(n_pts), jj], best_e)
    hit = best_k >= 0
    out[hit] = ck[best_e[hit]]
    passes[hit] = cn[best_e[hit]]
    clean[hit] = cc[best_e[hit]]
    return (out, passes) if with_passes else out

  def lookup_slow(self, lats, lons, bearings_deg, with_passes=False):
    """the previous per-cell loop (kept for tests: tools compare it with lookup())"""
    out = np.full(len(lats), np.nan)
    passes = np.zeros(len(lats), dtype=np.int32)
    clean = np.zeros(len(lats), dtype=bool)
    self.last_clean = clean
    if self.db is None:
      return (out, passes) if with_passes else out
    for i, (la, lo, br) in enumerate(zip(lats, lons, bearings_deg)):
      m_lon = M_LON * math.cos(math.radians(la))
      ci = round(la * M_LAT / self.CELL_M)
      cj = round(lo * m_lon / self.CELL_M)
      hb = int((br % 180.0) // self.HBIN)
      cells = self._tile((int((la + 90) / TILE) << 16) | int((lo + 180) / TILE))
      best = None; best_n = 0; best_c = False
      for di in (-2, -1, 0, 1, 2):
        for dj in (-2, -1, 0, 1, 2):
          for h, k, cla, clo, n in cells.get((ci + di, cj + dj), ()):
            if min((h - hb) % self.NHB, (hb - h) % self.NHB) > 1:
              continue
            if math.hypot((cla - la) * M_LAT, (clo - lo) * m_lon) > self.RADIUS_M:
              continue
            if best is None or k > best:
              best, best_n, best_c = k, n & 0x7f, bool(n & 0x80)
      if best is not None:
        out[i] = best
        passes[i] = best_n
        clean[i] = best_c
    return (out, passes) if with_passes else out


class RoadAhead:
  def __init__(self, path=ROADS_DB, horizon_m=450.0, smooth_m=SMOOTH_M, extra_smooth=()):
    self.tiles = _Tiles(path)
    self.horizon_m = horizon_m
    self.smooth_m = smooth_m
    self.extra_smooth = tuple(extra_smooth)
    self.k_extra: dict = {}       # smoothing width -> curvature array for the last update
    self.ended_at_junction = False
    self.memory = BendMemory()
    self.steer_limits = SteerLimits()
    self.a_steer = None           # learned cornering limit along the path (inf = none) for the last update
    self.k_mem = None             # remembered |curvature| along the path (NaN = never driven) for the last update
    self.n_mem = None
    self.c_mem = None
    self.line_q = None            # map line quality per path point (_line_quality)
    self.mem_rejected = None      # memory readings ignored: not a bend of this road (MEM_MAP_CHECK)
    self.available = self.tiles.db is not None
    self._local = None        # (lat0, lon0, [xy polylines]) cached around the car
    self._last_line = None    # (line index in local set, direction) of the previous match
    self.matched = False
    self.snap_dist = 99.0
    self.road_class = None
    self._cls: list = []

  # ---- local ENU working set ----
  def _xy(self, pts, lat0, lon0):
    return np.c_[(pts[:, 1] - lon0) * M_LON * math.cos(math.radians(lat0)), (pts[:, 0] - lat0) * M_LAT]

  def _ensure_local(self, lat, lon):
    if self._local is not None:
      lat0, lon0, _ = self._local
      dx = (lon - lon0) * M_LON * math.cos(math.radians(lat0)); dy = (lat - lat0) * M_LAT
      if math.hypot(dx, dy) < 0.4 * self.horizon_m:
        return
    lines = self.tiles.around(lat, lon, 2.2 * self.horizon_m)
    self._local = (lat, lon, [self._xy(p, lat, lon) for _, p in lines])
    self._cls = [c for c, _ in lines]
    # LOCAL PATCH (2026-12-15): LiDAR-traced lines (~/homelab/mapcal/sat/area_build.py) have a point every ~4 m and
    # are already smooth; map (OSM) lines have points every 20-50 m. Recognised by spacing, no file-format change.
    self._traced = []
    for l in self._local[2]:
      seg = np.hypot(*np.diff(l, axis=0).T) if len(l) > 1 else np.zeros(0)
      self._traced.append(bool(len(l) >= 20 and np.median(seg) < TRACED_SPACING_M))
    self._ends = None
    self._last_line = None

  def _end_index(self):
    if self._ends is None:
      lines = self._local[2]
      self._ends = np.array([[*l[0], *l[-1]] for l in lines]) if lines else np.zeros((0, 4))
    return self._ends

  # ---- snapping ----
  def _snap(self, x, y, hdg):
    best = None
    lines = self._local[2]
    hv = np.array([math.sin(hdg), math.cos(hdg)])
    for li, l in enumerate(lines):
      if not (l[:, 0].min() - SNAP_MAX_M <= x <= l[:, 0].max() + SNAP_MAX_M and
              l[:, 1].min() - SNAP_MAX_M <= y <= l[:, 1].max() + SNAP_MAX_M):
        continue
      a = l[:-1]; d = np.diff(l, axis=0); L2 = np.maximum((d ** 2).sum(1), 1e-6)
      t = np.clip(((x - a[:, 0]) * d[:, 0] + (y - a[:, 1]) * d[:, 1]) / L2, 0, 1)
      px = a[:, 0] + t * d[:, 0]; py = a[:, 1] + t * d[:, 1]
      dist = np.hypot(px - x, py - y)
      u = d / np.sqrt(L2)[:, None]
      cosang = u @ hv
      for direction in (1, -1):
        ang = np.degrees(np.arccos(np.clip(direction * cosang, -1, 1)))
        cost = dist + 0.4 * ang
        ok = (dist < SNAP_MAX_M) & (ang < SNAP_HEADING_DEG)
        if not ok.any():
          continue
        cost = np.where(ok, cost, np.inf)
        if self._last_line == (li, direction):
          cost = cost - 6.0          # stick with the road already being followed
        elif self.road_class in HIGHWAY:
          # on a highway: its next pieces count as the same road; a ramp beside it only wins when the car is
          # clearly on the ramp (well away from the highway line), not from GPS wobble at the split
          if self._cls[li] in HIGHWAY:
            cost = cost - 6.0
          elif self._cls[li] == LINK:
            cost = cost + 10.0
        si = int(np.argmin(cost))
        if best is None or cost[si] < best[0]:
          best = (cost[si], li, direction, si, t[si], dist[si])
    return best

  # ---- follow the road ahead ----
  def _path_ahead(self, li, direction, si, t, x, y):
    lines = self._local[2]
    l = lines[li]
    p0 = l[si] + t * (l[si + 1] - l[si])
    pts = [p0]
    if direction == 1:
      pts.extend(l[si + 1:])
    else:
      pts.extend(l[si::-1])
    vcls = [self._cls[li]] * len(pts)   # road class of each path point (map line quality features)
    vtr = [self._traced[li] if li < len(getattr(self, "_traced", [])) else False] * len(pts)
    total = float(np.sum(np.hypot(*np.diff(np.array(pts), axis=0).T))) if len(pts) > 1 else 0.0
    cur_li = li
    visited = {li}
    self.ended_at_junction = False
    ends = self._end_index()
    while total < self.horizon_m and len(pts) >= 2:
      tip = pts[-1]; prev = pts[-2]
      hd = math.atan2(tip[0] - prev[0], tip[1] - prev[1])
      cand = []
      if len(ends):
        for col, rev in ((0, False), (2, True)):     # candidate starts at its first point, or (reversed) at its last
          dd = np.hypot(ends[:, col] - tip[0], ends[:, col + 1] - tip[1])
          for cj in np.where(dd < JOIN_M)[0]:
            if cj in visited:
              continue
            cl = lines[cj][::-1] if rev else lines[cj]
            if len(cl) < 2:
              continue
            nd = math.atan2(cl[1][0] - cl[0][0], cl[1][1] - cl[0][1])
            turn = abs((nd - hd + math.pi) % (2 * math.pi) - math.pi)
            cand.append((turn, cj, cl))
      if not cand:
        self.ended_at_junction = True     # dead end / no data: unknown beyond here
        break
      if self._cls[cur_li] in HIGHWAY:
        hw = [c_ for c_ in cand if self._cls[c_[1]] in HIGHWAY and c_[0] <= math.radians(75)]
        if hw:
          cand = hw
        if len(cand) > 1:   # a fork: the branch whose direction ~HWY_FORK_CHORD_M on stays closest to the road's
          def _keeps(c_):
            cl_ = c_[2]
            dd_ = np.r_[0, np.cumsum(np.hypot(*np.diff(cl_, axis=0).T))]
            q = cl_[min(int(np.searchsorted(dd_, HWY_FORK_CHORD_M)), len(cl_) - 1)]
            ch = math.atan2(q[0] - cl_[0][0], q[1] - cl_[0][1])
            return abs((ch - hd + math.pi) % (2 * math.pi) - math.pi)
          cand = [min(cand, key=_keeps)]
      turn, cj, cl = min(cand, key=lambda c: c[0])
      if turn > math.radians(75):      # only sharp turns left: road ends here (junction), stop
        self.ended_at_junction = True
        break
      visited.add(cj)
      seg = cl[1:]
      total += float(np.sum(np.hypot(*np.diff(np.vstack([pts[-1], seg]), axis=0).T)))
      pts.extend(seg)
      vcls.extend([self._cls[cj]] * len(seg))
      vtr.extend([self._traced[cj] if cj < len(getattr(self, "_traced", [])) else False] * len(seg))
      cur_li = cj
    self._path_cls = np.array(vcls)
    self._path_tr = np.array(vtr, dtype=bool)
    return np.array(pts)

  @staticmethod
  def _line_quality(s, path, d, pcls):
    """LOCAL PATCH (2026-12-14): how trustworthy the map line is around each path point (map_curve per-bend margin,
    ~/homelab/mapcal/rt/confidence.py). Per point: road class, median map-point spacing within +-60 m, map points
    within +-80 m, zig-zag share (turning the 'wrong' way within +-80 m). None if unavailable.
    2026-12-15: vectorised (the per-point loop took 10-70 ms per GPS fix on a desktop CPU and starved plannerd ->
    'communication issue'); identical results, _line_quality_slow kept for the test."""
    if pcls is None or len(d) < 3:
      return None
    s = np.asarray(s, dtype=float)
    n = len(s)
    cls = np.asarray(pcls)[np.minimum(np.searchsorted(d, s), len(pcls) - 1)].astype(np.int16)
    # spacing: median gap between the map points within +-60 m (points are contiguous since d is increasing)
    lo6 = np.searchsorted(d, s - 60.0, side="left"); hi6 = np.searchsorted(d, s + 60.0, side="right")
    ng = hi6 - lo6 - 1                                # gaps inside the window
    gaps = np.diff(d)
    sp = np.full(n, 50.0)
    has = ng >= 1
    if has.any():
      W = int(ng[has].max())
      idx = lo6[:, None] + np.arange(W)[None, :]
      valid = np.arange(W)[None, :] < ng[:, None]
      g = np.where(valid, gaps[np.minimum(idx, len(gaps) - 1)], np.nan)
      sp[has] = np.nanmedian(g[has], axis=1)
    lo8 = np.searchsorted(d, s - 80.0, side="left"); hi8 = np.searchsorted(d, s + 80.0, side="right")
    npts = (hi8 - lo8).astype(np.int32)
    # zig-zag: turns at inner map points within +-80 m; share of turning against the main direction
    h = np.unwrap(np.arctan2(np.diff(path[:, 0]), np.diff(path[:, 1])))
    t = np.diff(h)
    dv = d[1:-1]
    c_t = np.r_[0.0, np.cumsum(t)]; c_a = np.r_[0.0, np.cumsum(np.abs(t))]
    c_p = np.r_[0.0, np.cumsum(np.where(t > 0, t, 0.0))]; c_n = np.r_[0.0, np.cumsum(np.where(t < 0, -t, 0.0))]
    a0 = np.searchsorted(dv, s - 80.0, side="left"); a1 = np.searchsorted(dv, s + 80.0, side="right")
    tot = c_a[a1] - c_a[a0]; net = c_t[a1] - c_t[a0]
    wrong = np.where(net < 0, c_p[a1] - c_p[a0], c_n[a1] - c_n[a0])   # main = sign(net), 0 counts as left (+1)
    zig = np.where(tot > 0, wrong / np.where(tot > 0, tot, 1.0), 0.0)
    return dict(cls=cls, sp=sp, npts=npts, zig=zig)

  @staticmethod
  def _line_quality_slow(s, path, d, pcls):
    """LOCAL PATCH (2026-12-14): how trustworthy the map line is around each path point (map_curve per-bend margin,
    ~/homelab/mapcal/rt/confidence.py). Per point: road class, median map-point spacing within +-60 m, map points
    within +-80 m, zig-zag share (turning the 'wrong' way within +-80 m). None if unavailable."""
    if pcls is None or len(d) < 3:
      return None
    h = np.unwrap(np.arctan2(np.diff(path[:, 0]), np.diff(path[:, 1])))
    t = np.diff(h)                              # turn at each inner map point
    dv = d[1:-1]
    n = len(s)
    cls = np.empty(n, dtype=np.int16); sp = np.empty(n); npts = np.empty(n, dtype=np.int32); zig = np.empty(n)
    for i, si in enumerate(s):
      cls[i] = pcls[min(int(np.searchsorted(d, si)), len(pcls) - 1)]
      w6 = np.abs(d - si) <= 60.0
      dd = np.diff(d[w6])
      sp[i] = float(np.median(dd)) if len(dd) else 50.0
      w8 = np.abs(d - si) <= 80.0
      npts[i] = int(w8.sum())
      tw = t[np.abs(dv - si) <= 80.0]
      tot = float(np.sum(np.abs(tw)))
      if tot > 0:
        main = np.sign(np.sum(tw)) or 1.0
        zig[i] = float(np.sum(np.abs(tw[np.sign(tw) == -main]))) / tot
      else:
        zig[i] = 0.0
    return dict(cls=cls, sp=sp, npts=npts, zig=zig)

  @staticmethod
  def _mem_off_road(k_mem, k_map):
    """True where the remembered bend is not a bend of the road ahead (see MEM_MAP_CHECK)"""
    km = np.nan_to_num(np.abs(np.asarray(k_mem, dtype=float)))
    kp = np.abs(np.asarray(k_map, dtype=float))
    n1, n2 = int(round(MEM_CHECK_M / STEP_M)), int(round(MEM_CHECK_MAP_M / STEP_M))
    h_mem = np.convolve(np.pad(km, n1), np.ones(2 * n1 + 1), mode="valid") * STEP_M
    h_map = np.convolve(np.pad(kp, n2), np.ones(2 * n2 + 1), mode="valid") * STEP_M
    return np.isfinite(np.asarray(k_mem, dtype=float)) & (h_mem > MEM_CHECK_MIN_RAD) & (h_map < MEM_CHECK_RATIO * h_mem)

  def update(self, lat, lon, bearing_deg):
    """Returns (s, k): distance ahead (m) and signed curvature (1/m, left positive) at STEP_M spacing, or None."""
    self.matched = False
    if not self.available:
      return None
    self._ensure_local(lat, lon)
    lat0, lon0, _ = self._local
    x = (lon - lon0) * M_LON * math.cos(math.radians(lat0)); y = (lat - lat0) * M_LAT
    snap = self._snap(x, y, math.radians(bearing_deg))
    if snap is None:
      self._last_line = None
      return None
    _, li, direction, si, t, dist = snap
    self._last_line = (li, direction)
    self.road_class = self._cls[li]
    self.snap_dist = float(dist)
    path = self._path_ahead(li, direction, si, t, x, y)
    if len(path) < 3:
      return None
    seg = np.hypot(*np.diff(path, axis=0).T)
    keep = np.r_[True, seg > 0.05]
    path = path[keep]
    pcls = self._path_cls[keep] if getattr(self, "_path_cls", None) is not None and len(self._path_cls) == len(keep) else None
    ptr = self._path_tr[keep] if getattr(self, "_path_tr", None) is not None and len(self._path_tr) == len(keep) else None
    d = np.r_[0, np.cumsum(np.hypot(*np.diff(path, axis=0).T))]
    if d[-1] < 3 * STEP_M:
      return None
    s = np.arange(0, d[-1], STEP_M)
    px, py = np.interp(s, d, path[:, 0]), np.interp(s, d, path[:, 1])
    hdg = np.unwrap(np.arctan2(np.gradient(px), np.gradient(py)))
    k_raw = -np.gradient(hdg, STEP_M)   # heading clockwise from north -> left turn = decreasing heading

    def smooth(width):
      n = max(1, int(round(width / STEP_M)))
      if n <= 1:
        return k_raw
      w = np.hanning(2 * n + 1); w /= w.sum()
      return np.convolve(np.pad(k_raw, n, mode="edge"), w, mode="valid")
    k = smooth(self.smooth_m)
    self.k_extra = {wd: smooth(wd) for wd in self.extra_smooth}
    self.line_q = self._line_quality(s, path, d, pcls)
    if self.line_q is not None:
      self.line_q["traced"] = (ptr[np.clip(np.searchsorted(d, s), 0, len(ptr) - 1)] if ptr is not None
                               else np.zeros(len(s), dtype=bool))
    # remembered bends along the path (from your own drives)
    self.k_mem = None
    self.n_mem = None             # number of separate drives behind each k_mem reading
    self.c_mem = None             # reading has the clean-drive mark (one clean drive is enough, 2026-12-14)
    clat = math.cos(math.radians(lat0))
    plat = lat0 + py / M_LAT
    plon = lon0 + px / (M_LON * clat)
    brg = np.degrees(np.arctan2(np.gradient(px), np.gradient(py))) % 360.0
    if self.memory.available:
      self.k_mem, self.n_mem = self.memory.lookup(plat, plon, brg, with_passes=True)
      self.c_mem = self.memory.last_clean
      if MEM_MAP_CHECK and self.k_mem is not None:
        # highways are drawn as long straight pieces with small kinks: judge them on the longest smoothing
        k_chk = self.k_extra[max(self.k_extra)] if (self.road_class in HIGHWAY and self.k_extra) else k
        self.mem_rejected = self._mem_off_road(self.k_mem, k_chk)
        if self.mem_rejected.any():
          self.k_mem = np.where(self.mem_rejected, np.nan, self.k_mem)
          self.n_mem = np.where(self.mem_rejected, 0, self.n_mem)
          self.c_mem = np.where(self.mem_rejected, False, self.c_mem)
    # bends where steering ran out before: their own cornering limit (inf elsewhere)
    self.steer_limits.maybe_reload(time.monotonic())
    self.a_steer = self.steer_limits.lookup(plat, plon, brg)
    self.matched = True
    return s, k
