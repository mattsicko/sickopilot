"""
LOCAL PATCH (sickopilot, 2026-12-04): per-drive stats for the home screen "Last Drive" card (no comma servers needed).

Fed from plannerd (runs only while driving; a new plannerd = a new drive). Adds up distance, time, and time with
steering / cruise engaged, and writes them atomically to STATS_FILE every 10 s:
  {"start": epoch, "end": epoch, "dist_m": .., "time_s": .., "lat_s": .., "long_s": ..}
"""
import json
import os
import time

STATS_FILE = os.getenv("SP_DRIVE_STATS_FILE", "/data/sp_drive_stats.json")
WRITE_S = 10.0
MIN_DIST_M = 200.0     # don't overwrite the last drive with a few metres of shuffling in the driveway


class DriveStats:
  def __init__(self):
    self.start = time.time()
    self.dist_m = self.time_s = self.lat_s = self.long_s = 0.0
    self._t = None
    self._last_write = time.monotonic()

  def update(self, sm):
    now = time.monotonic()
    if self._t is not None:
      dt = min(now - self._t, 0.5)
      self.time_s += dt
      self.dist_m += max(float(sm['carState'].vEgo), 0.0) * dt
      cc = sm['carControl']
      if cc.latActive:
        self.lat_s += dt
      if cc.longActive:
        self.long_s += dt
    self._t = now
    if now - self._last_write > WRITE_S:
      self._last_write = now
      self.write()

  def write(self):
    if self.dist_m < MIN_DIST_M:
      return
    try:
      d = {"start": self.start, "end": time.time(), "dist_m": round(self.dist_m, 1), "time_s": round(self.time_s, 1),
           "lat_s": round(self.lat_s, 1), "long_s": round(self.long_s, 1)}
      with open(STATS_FILE + ".tmp", "w") as f:
        json.dump(d, f)
      os.replace(STATS_FILE + ".tmp", STATS_FILE)
    except OSError:
      pass
