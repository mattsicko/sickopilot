"""Bend memory builder (runs on simlab): learns how sharp every bend you've driven really is.

1) per log segment -> compact track cached in /data/tracks/<segment>.npz
     10 Hz: lat, lon, bearing, speed, |curvature| actually driven, GPS accuracy, driver steering
     curvature (2026-12-04): gyro yaw rate / speed (livePose) = the true shape of the path, independent of speed and of
     the steering model; steering-angle curvature (controlsState) is the backup for drives without gyro data. The GPS
     heading change over +-15 m of travel cross-checks each sample: where GPS and gyro disagree badly (GPS glitch,
     multipath) the sample is dropped. Measured on 34k bend samples: gyro, steering and GPS agree within ~1-2% on
     average; spread steering 3%, GPS 8%.
2) all tracks -> grid of ~5 m cells x heading (mod 180 deg, 20 deg bins): per cell and pass the max |curvature|;
   across passes the median (+ number of passes)
   passes (2026-12-04) = separate drives that measured the bend within one cell (~5-7 m) and one heading bin: drives on
   slightly different lines land in neighbouring cells, so a per-cell count said "1 drive" on roads driven 3+ times
3) -> /data/out/bendmem.sqlite, tiled exactly like roads.sqlite (0.02 deg), for the comma to look up along the road
     ahead. Blob per tile (zlib): N x [int32 lat*1e6, int32 lon*1e6, uint8 heading bin, uint16 |k|*1e5, uint8 passes]
usage: bendmem_build.py [--rebuild]
"""
import glob, os, sqlite3, struct, sys, time, zlib
from collections import defaultdict
import numpy as np
from openpilot.tools.lib.logreader import LogReader

LOGS, TRACKS, OUT = "/data/logs", "/data/tracks", "/data/out"
CELL_M = 5.0
HBIN = 20.0
TILE = 0.02
M_LAT = 110540.0
os.makedirs(TRACKS, exist_ok=True); os.makedirs(OUT, exist_ok=True)


TRACK_VERSION = 2
GPS_HALF_M = 15.0


def extract(path):
  gps, ctl, gyro = [], [], []
  st = {}
  for m in LogReader(path, sort_by_time=True):
    w = m.which(); t = m.logMonoTime * 1e-9
    if w == "livePose":
      gyro.append((t, m.livePose.angularVelocityDevice.z))
    elif w == "gpsLocationExternal":
      g = m.gpsLocationExternal
      if g.hasFix:
        gps.append((t, g.latitude, g.longitude, g.bearingDeg, g.speed, g.horizontalAccuracy))
    elif w == "carState":
      st["v"] = m.carState.vEgo; st["p"] = m.carState.steeringPressed
    elif w == "controlsState" and "v" in st:
      if not ctl or t - ctl[-1][0] >= 0.1:
        ctl.append((t, abs(m.controlsState.curvature), st["v"], float(st["p"])))
  if len(gps) < 10 or len(ctl) < 10:
    return None
  g = np.array(gps); c = np.array(ctl)
  ok = (c[:, 0] >= g[0, 0]) & (c[:, 0] <= g[-1, 0])
  c = c[ok]
  if not len(c):
    return None
  hd = np.unwrap(np.radians(g[:, 3]))
  t = c[:, 0]; v = c[:, 2]
  k_steer = c[:, 1]
  if len(gyro) > 20:
    y = np.array(gyro)
    k_gyro = np.abs(np.interp(t, y[:, 0], y[:, 1])) / np.maximum(v, 1.0)
    has_gyro = (t >= y[0, 0]) & (t <= y[-1, 0])
  else:
    k_gyro = np.full_like(t, np.nan); has_gyro = np.zeros(len(t), dtype=bool)
  k = np.where(has_gyro, k_gyro, k_steer)
  # GPS cross-check: heading change per metre over +-15 m of travel
  s = np.concatenate([[0], np.cumsum(np.diff(g[:, 0]) * g[1:, 4])])
  s_t = np.interp(t, g[:, 0], s); hd_t = np.interp(t, g[:, 0], hd)
  k_gps = np.abs(np.interp(s_t + GPS_HALF_M, s_t, hd_t) - np.interp(s_t - GPS_HALF_M, s_t, hd_t)) / (2 * GPS_HALF_M)
  big = np.maximum(k, k_gps)
  gps_bad = (big > 1 / 400) & (np.abs(k - k_gps) > 0.5 * big + 0.002)
  # steering and gyro wildly apart (sensor glitch / wheel slip): don't trust either
  sens_bad = has_gyro & (np.maximum(k_gyro, k_steer) > 1 / 400) & \
             (np.abs(k_gyro - k_steer) > 0.4 * np.maximum(k_gyro, k_steer) + 0.002)
  ok = ~(gps_bad | sens_bad)
  return dict(t=t, lat=np.interp(t, g[:, 0], g[:, 1]), lon=np.interp(t, g[:, 0], g[:, 2]),
              hdg=np.degrees(hd_t) % 360, acc=np.interp(t, g[:, 0], g[:, 5]),
              k=k, k_steer=k_steer, k_gyro=k_gyro, k_gps=k_gps, ok=ok, v=v, pressed=c[:, 3],
              version=np.array([TRACK_VERSION]))


def _extract_cache(p):
  seg = p.split("/")[-2]
  try:
    d = extract(p)
  except Exception as e:
    print("skip", seg, str(e)[:80]); d = None
  np.savez_compressed(f"{TRACKS}/{seg}.npz", **(d or {"empty": np.zeros(0)}))


def tracks(rebuild=False):
  paths = sorted(glob.glob(f"{LOGS}/*/rlog.zst"))
  def stale(p):
    f = f"{TRACKS}/{p.split('/')[-2]}.npz"
    if not os.path.exists(f):
      return True
    try:
      d = np.load(f)
      if "empty" in d.files:          # segment had no usable GPS/controls data; nothing to redo
        return False
      return "version" not in d.files or int(d["version"][0]) < TRACK_VERSION
    except Exception:
      return True
  todo = [p for p in paths if rebuild or stale(p)]
  if todo:   # new segments: read the logs on all cores
    from multiprocessing import Pool
    with Pool(os.cpu_count()) as pool:
      pool.map(_extract_cache, todo, chunksize=1)
  out = []
  for p in paths:
    seg = p.split("/")[-2]
    d = dict(np.load(f"{TRACKS}/{seg}.npz"))
    if d and "lat" in d and len(d["lat"]):
      out.append((seg.rsplit("--", 1)[0], d))
  return out


def build(trs):
  per_pass = defaultdict(dict)       # cell -> {route: max |k|}
  for route, d in trs:
    sel = (d["v"] > 5.0) & (d["acc"] < 10.0)
    if "ok" in d:
      sel &= d["ok"].astype(bool)
    lat, lon, hdg, k = d["lat"][sel], d["lon"][sel], d["hdg"][sel], d["k"][sel]
    m_lon = 111320.0 * np.cos(np.radians(lat))
    ci = np.round(lat * M_LAT / CELL_M).astype(np.int64)
    cj = np.round(lon * m_lon / CELL_M).astype(np.int64)
    hb = ((hdg % 180.0) // HBIN).astype(np.int64)
    for a, b, h, kk in zip(ci, cj, hb, k):
      key = (int(a), int(b), int(h))
      cur = per_pass[key].get(route)
      if cur is None or kk > cur:
        per_pass[key][route] = float(kk)
  nh = int(round(180.0 / HBIN))
  cells = []
  for (a, b, h), passes in per_pass.items():
    lat = a * CELL_M / M_LAT
    lon = b * CELL_M / (111320.0 * np.cos(np.radians(lat)))
    drives = set()
    for da in (-1, 0, 1):
      for db in (-1, 0, 1):
        for dh in (-1, 0, 1):
          q = per_pass.get((a + da, b + db, (h + dh) % nh))
          if q:
            drives.update(q)
    cells.append((lat, lon, h, float(np.median(list(passes.values()))), len(drives)))
  return cells


def write(cells, OUT=OUT):
  tiles = defaultdict(list)
  for lat, lon, h, k, n in cells:
    tiles[(int((lat + 90) / TILE) << 16) | int((lon + 180) / TILE)].append((int(round(lat * 1e6)), int(round(lon * 1e6)),
                                                                           h, min(int(round(k * 1e5)), 65535), min(n, 255)))
  tmp = f"{OUT}/bendmem.sqlite.tmp"
  if os.path.exists(tmp):
    os.remove(tmp)
  db = sqlite3.connect(tmp)
  db.execute("CREATE TABLE t(k INTEGER PRIMARY KEY, d BLOB)")
  db.execute("CREATE TABLE meta(key TEXT PRIMARY KEY, value TEXT)")
  for key, rows in tiles.items():
    blob = b"".join(struct.pack("<iiBHB", *r) for r in rows)
    db.execute("INSERT INTO t VALUES (?, ?)", (key, zlib.compress(blob, 9)))
  db.execute("INSERT INTO meta VALUES ('built', ?)", (str(time.time()),))
  db.execute("INSERT INTO meta VALUES ('cells', ?)", (str(len(cells)),))
  db.commit(); db.close()
  os.replace(tmp, f"{OUT}/bendmem.sqlite")
  return len(tiles)


if __name__ == "__main__":
  t0 = time.time()
  trs = tracks("--rebuild" in sys.argv)
  if "--exclude" in sys.argv:   # leave a drive out (to test on it honestly)
    ex = sys.argv[sys.argv.index("--exclude") + 1]
    trs = [(r, d) for r, d in trs if not r.startswith(ex)]
  if "--out" in sys.argv:
    OUT = sys.argv[sys.argv.index("--out") + 1]; os.makedirs(OUT, exist_ok=True)
  cells = build(trs)
  nt = write(cells, OUT)
  ks = np.array([c[3] for c in cells]); ps = np.array([c[4] for c in cells])
  print(f"drives {len(set(r for r, _ in trs))}, segments {len(trs)}; cells {len(cells)} (~{len(cells) * CELL_M / 1609:.0f} mi of lane), "
        f"tiles {nt}; cells driven 2+ times {np.sum(ps >= 2)}; bends sharper than R300 m: {np.sum(ks > 1 / 300)}; "
        f"{os.path.getsize(OUT + '/bendmem.sqlite') / 1e6:.1f} MB; {time.time() - t0:.0f} s")
