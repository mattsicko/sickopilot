#!/usr/bin/env python3
"""
LOCAL PATCH (sickopilot, 2026-12-04): the comma learns new roads and bends by itself after every drive.

Runs only while parked (manager: only_offroad, so it is stopped the moment the car starts). Every CHECK_S:
  1. finished drives recorded by plannerd (TRACK_DIR/live/<route>.*.bin) -> one track each, TRACK_DIR/<route>--live.npz
     (raw files are kept in TRACK_DIR/done/ for KEEP_RAW_DAYS so the home server can back them up)
  2. any new track -> rebuild the bend memory from every track on the comma (bendmem_core, same code as simlab) and
     swap it in atomically: MEM_PATH (roads ahead reads it within 30 s), previous copy kept as MEM_PATH.prev.
     A new memory with fewer cells than the current one is set aside (.rejected) instead: drives only ever add road.
  3. SYNC_DIR/lane_mi + SYNC_DIR/learned for the home screen "Last Drive" card.
  4. (2026-12-11) steering + lane analysis of each finished drive (steer_learn): bends where steering ran out (full
     torque or running wide) -> STEER_LIMITS (map_curve plans them with that bend's cornering limit), lane-keeping
     report -> SYNC_DIR/lane.json.
Tracks from before this existed were copied over once from simlab (TRACK_DIR/<route>--<segment>.npz).
"""
import glob
import json
import os
import shutil
import time

import numpy as np

from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.selfdrive.controls.lib import bendmem_core as core
from openpilot.sunnypilot.selfdrive.controls.lib.track_recorder import TRACK_DIR, LIVE_DIR, read_live, read_steer
from openpilot.sunnypilot.selfdrive.controls.lib import steer_learn

MEM_PATH = os.getenv("BENDMEM_DB", "/data/nav/bendmem.sqlite")
STEER_EVENTS = os.getenv("SP_STEER_EVENTS", "/data/nav/steer_events.json")
STEER_LIMITS = os.getenv("SP_STEER_LIMITS", "/data/nav/steer_limits.json")
SYNC_DIR = os.getenv("SP_SYNC_DIR", "/data/sp_sync")
DONE_DIR = os.path.join(TRACK_DIR, "done")
CHECK_S = 60.0
SETTLE_S = 20.0          # raw files untouched this long = that drive is finished
KEEP_RAW_DAYS = 30
MIN_KEEP_FRAC = 0.98     # new memory must keep at least this share of the current cells
MIN_KEEP_FRAC_NEW_RULES = 0.90   # ...unless the build rules changed (core.BUILD_VERSION; v2 drops junction turns, ~2-3%)


def drive_id(path):
  return os.path.basename(path)[:-4].rsplit("--", 1)[0]


def _atomic_write(path, text):
  tmp = path + ".tmp"
  with open(tmp, "w") as f:
    f.write(text)
  os.replace(tmp, path)


def convert_finished():
  """raw drives -> tracks. Returns number of new tracks."""
  routes = {}
  for p in glob.glob(os.path.join(LIVE_DIR, "*.bin")):
    routes.setdefault(os.path.basename(p).rsplit(".", 2)[0], []).append(p)
  new = 0
  now = time.time()
  for route, files in routes.items():
    if now - max(os.path.getmtime(f) for f in files) < SETTLE_S:
      continue
    gps, ctl, gyro = read_live(route)
    try:   # steering / lane analysis: never blocks the bend memory
      steer = read_steer(route)
      if len(steer):
        store = steer_learn.Store(STEER_EVENTS, STEER_LIMITS, os.path.join(SYNC_DIR, "lane.json"))
        ev, cl, rep = store.add_drive(route, steer, gps)
        limits = store.save()
        cloudlog.info(f"bendlearnd: steering {route}: {len(ev)} events, {len(cl)} clear passes, {len(limits)} bends limited, "
                      f"lane {rep}")
    except Exception:
      cloudlog.exception("bendlearnd: steering analysis failed")
    tr = core.make_track(gps, ctl, gyro)
    if tr is not None:
      out = os.path.join(TRACK_DIR, f"{route}--live.npz")
      tmp = out + ".tmp.npz"
      np.savez_compressed(tmp, **tr)
      os.replace(tmp, out)
      new += 1
      cloudlog.info(f"bendlearnd: track {route}: {len(tr['t'])} samples")
    else:
      cloudlog.info(f"bendlearnd: {route} too short for a track")
    os.makedirs(DONE_DIR, exist_ok=True)
    for f in files:
      shutil.move(f, os.path.join(DONE_DIR, os.path.basename(f)))
  # old raw files: the tracks have what the memory needs
  for f in glob.glob(os.path.join(DONE_DIR, "*.bin")):
    if now - os.path.getmtime(f) > KEEP_RAW_DAYS * 86400:
      os.remove(f)
  return new


def load_tracks():
  trs = []
  for p in sorted(glob.glob(os.path.join(TRACK_DIR, "*.npz"))):
    try:
      with np.load(p) as z:
        if "lat" not in z.files:
          continue
        trs.append((drive_id(p), {k: z[k] for k in ("t", "lat", "lon", "hdg", "k", "v", "acc", "ok") if k in z.files}))
    except Exception:
      cloudlog.exception(f"bendlearnd: bad track {p}")
  return trs


def rebuild(params):
  t0 = time.monotonic()
  trs = load_tracks()
  if not trs:
    return False
  cells = core.build(trs)
  n_new = len(cells[0])
  n_old = 0
  keep = MIN_KEEP_FRAC
  if os.path.exists(MEM_PATH):
    try:
      n_old = len(core.read_cells(MEM_PATH))
      if core.build_version(MEM_PATH) != core.BUILD_VERSION:
        keep = MIN_KEEP_FRAC_NEW_RULES
    except Exception:
      cloudlog.exception("bendlearnd: current memory unreadable")
  if params.get_bool("IsOnroad"):
    return False
  if n_new < n_old * keep:
    core.write(cells, MEM_PATH + ".rejected")
    cloudlog.error(f"bendlearnd: new memory has {n_new} cells vs {n_old} now - kept the current one")
    return False
  if os.path.exists(MEM_PATH):
    shutil.copy2(MEM_PATH, MEM_PATH + ".prev")
  core.write(cells, MEM_PATH)
  os.makedirs(SYNC_DIR, exist_ok=True)
  _atomic_write(os.path.join(SYNC_DIR, "lane_mi"), f"{round(n_new * core.CELL_M / 1609.34)}\n")
  _atomic_write(os.path.join(SYNC_DIR, "learned"), f"{int(time.time())}\n")
  _atomic_write(os.path.join(SYNC_DIR, "learn.json"), json.dumps({   # home screen sickopilot card
    "t": int(time.time()), "mi": round(n_new * core.CELL_M / 1609.34, 1),
    "added_mi": round(max(n_new - n_old, 0) * core.CELL_M / 1609.34, 1), "drives": len(set(d for d, _ in trs))}) + "\n")
  cloudlog.info(f"bendlearnd: memory rebuilt from {len(set(d for d, _ in trs))} drives: {n_old} -> {n_new} cells "
                f"in {time.monotonic() - t0:.1f} s")
  return True


_rules_tried = False


def _old_rules():
  """memory built with older rules (core.BUILD_VERSION): rebuild once right away, not only after the next drive"""
  global _rules_tried
  if _rules_tried:
    return False
  _rules_tried = True
  try:
    return core.build_version(MEM_PATH) != core.BUILD_VERSION
  except Exception:
    return False


def main():
  try:
    os.nice(19)
  except OSError:
    pass
  params = Params()
  os.makedirs(LIVE_DIR, exist_ok=True)
  while True:
    try:
      if not params.get_bool("IsOnroad"):
        new = convert_finished()
        if new or not os.path.exists(MEM_PATH) or _old_rules():
          rebuild(params)
    except Exception:
      cloudlog.exception("bendlearnd: error")
    time.sleep(CHECK_S)


if __name__ == "__main__":
  main()
