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
from openpilot.sunnypilot.selfdrive.controls.lib import bendmem_core as core

LOGS, TRACKS, OUT = "/data/logs", "/data/tracks", "/data/out"
CELL_M = 5.0
HBIN = 20.0
TILE = 0.02
M_LAT = 110540.0
os.makedirs(TRACKS, exist_ok=True); os.makedirs(OUT, exist_ok=True)


TRACK_VERSION = core.TRACK_VERSION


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
  return core.make_track(gps, ctl, gyro)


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
  return core.build(trs)


def write(cells, OUT=OUT):
  return core.write(cells, f"{OUT}/bendmem.sqlite")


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
  ks, ps = cells[3], cells[4]
  print(f"drives {len(set(r for r, _ in trs))}, segments {len(trs)}; cells {len(ks)} (~{len(ks) * CELL_M / 1609:.0f} mi of lane), "
        f"tiles {nt}; cells driven 2+ times {np.sum(ps >= 2)}; bends sharper than R300 m: {np.sum(ks > 1 / 300)}; "
        f"{os.path.getsize(OUT + '/bendmem.sqlite') / 1e6:.1f} MB; {time.time() - t0:.0f} s")
