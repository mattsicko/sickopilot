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
"""
import os
import sqlite3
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
GPS_HALF_M = 15.0
MIN_V = 5.0              # m/s: slower samples say little about the bend
MAX_ACC = 10.0           # m: GPS accuracy needed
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


# cell keys packed into one int64: ci, cj (offset 2^24, 25 bits each), heading bin (4 bits)
_OFF = 1 << 24


def _pack(ci, cj, hb):
  return ((ci + _OFF) << 29) | ((cj + _OFF) << 4) | hb


def _unpack(key):
  return (key >> 29) - _OFF, ((key >> 4) & ((1 << 25) - 1)) - _OFF, key & 15


def build(tracks):
  """tracks: iterable of (drive_id, track dict); several dicts may share a drive (log segments).
  -> (lat, lon, hbin, k_median, drives) arrays, one entry per cell"""
  keys, vals, drv = [], [], []
  ids = {}
  for drive, d in tracks:
    if "lat" not in d or not len(d["lat"]):
      continue
    sel = (d["v"] > MIN_V) & (d["acc"] < MAX_ACC)
    if "ok" in d:
      sel &= d["ok"].astype(bool)
    if not sel.any():
      continue
    lat, lon, hdg, k = d["lat"][sel], d["lon"][sel], d["hdg"][sel], d["k"][sel]
    ci = np.round(lat * M_LAT / CELL_M).astype(np.int64)
    cj = np.round(lon * (M_LON * np.cos(np.radians(lat))) / CELL_M).astype(np.int64)
    hb = ((hdg % 180.0) // HBIN).astype(np.int64)
    keys.append(_pack(ci, cj, hb))
    vals.append(np.asarray(k, dtype=float))
    drv.append(np.full(len(k), ids.setdefault(drive, len(ids)), dtype=np.int64))
  if not keys:
    return tuple(np.zeros(0) for _ in range(5))
  key, val, dr = np.concatenate(keys), np.concatenate(vals), np.concatenate(drv)
  # 1) per cell and drive: max |k|
  o = np.lexsort((val, dr, key))
  key, val, dr = key[o], val[o], dr[o]
  last = np.r_[(key[1:] != key[:-1]) | (dr[1:] != dr[:-1]), True]
  key, val, dr = key[last], val[last], dr[last]          # sorted by key; val = max per (cell, drive)
  # 2) per cell: median across drives
  o = np.lexsort((val, key))
  key, val, dr = key[o], val[o], dr[o]
  start = np.r_[0, np.flatnonzero(key[1:] != key[:-1]) + 1]
  n = np.diff(np.r_[start, len(key)])
  med = 0.5 * (val[start + (n - 1) // 2] + val[start + n // 2])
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
  return lat, lon, hb, med, drives


def write(cells, out_path):
  """cells from build() -> sqlite at out_path (atomic: tmp + rename). Returns number of tiles."""
  lat, lon, hb, k, n = cells
  rows = np.zeros(len(lat), dtype=ROW)
  rows["lat"] = np.round(lat * 1e6).astype(np.int32)
  rows["lon"] = np.round(lon * 1e6).astype(np.int32)
  rows["h"] = hb
  rows["k"] = np.minimum(np.round(k * 1e5), 65535).astype(np.uint16)
  rows["n"] = np.minimum(n, 255)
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
  db.commit()
  db.close()
  with open(tmp, "rb") as f:
    os.fsync(f.fileno())
  os.replace(tmp, out_path)
  return len(start)


def read_cells(path):
  """all cells of a memory file -> structured array (lat, lon, h, k, n raw ints)"""
  db = sqlite3.connect(f"file:{path}?mode=ro", uri=True)
  try:
    parts = [np.frombuffer(zlib.decompress(b), dtype=ROW) for (b,) in db.execute("SELECT d FROM t")]
  finally:
    db.close()
  return np.concatenate(parts) if parts else np.zeros(0, dtype=ROW)
