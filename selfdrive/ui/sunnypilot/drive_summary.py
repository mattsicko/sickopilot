"""
LOCAL PATCH (sickopilot, 2026-12-04): home-screen "Last Drive" card (replaces the navigation card / comma prime ad).

Last drive: /data/sp_drive_stats.json, written by plannerd while driving (drive_stats.py): when, distance, duration,
% of the time with steering / cruise engaged.
Home server: /data/sp_sync/{checked,last_new,lane_mi}, written by commasync on sdr: when the last drive was copied to the
home server, how many miles of road the bend memory has learned, and when the comma last checked in.
Files are re-read every 5 s.
"""
import json
import os
import time
from datetime import datetime

import pyray as rl

from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

STATS_FILE = os.getenv("SP_DRIVE_STATS_FILE", "/data/sp_drive_stats.json")
SYNC_DIR = os.getenv("SP_SYNC_DIR", "/data/sp_sync")
BG = rl.Color(51, 51, 51, 255)
GREY = rl.Color(170, 170, 170, 255)
GREEN = rl.Color(40, 190, 95, 255)
BLUE = rl.Color(60, 140, 255, 255)


def _ago(t, now):
  d = max(now - t, 0)
  if d < 90:
    return "just now"
  if d < 3600:
    return f"{int(d // 60)} min ago"
  if d < 86400:
    h = int(d // 3600)
    return f"{h} hour{'s' if h != 1 else ''} ago"
  days = int(d // 86400)
  return f"{days} day{'s' if days != 1 else ''} ago"


def _when(t, now):
  dt, today = datetime.fromtimestamp(t), datetime.fromtimestamp(now).date()
  hm = dt.strftime("%I:%M %p").lstrip("0")
  if dt.date() == today:
    return f"Today {hm}"
  if (today - dt.date()).days == 1:
    return f"Yesterday {hm}"
  return dt.strftime("%a %b %d ") + hm


def _read(path, conv=float):
  try:
    with open(path) as f:
      return conv(f.read().strip())
  except (OSError, ValueError):
    return None


class DriveSummaryCard(Widget):
  def __init__(self):
    super().__init__()
    self.bold = gui_app.font(FontWeight.BOLD)
    self.semi = gui_app.font(FontWeight.SEMI_BOLD)
    self.normal = gui_app.font(FontWeight.NORMAL)
    self._t_read = -1e9
    self.stats = None
    self.sync = {}

  def _refresh(self):
    now = time.monotonic()
    if now - self._t_read < 5.0:
      return
    self._t_read = now
    try:
      with open(STATS_FILE) as f:
        self.stats = json.load(f)
    except (OSError, ValueError):
      self.stats = None
    self.sync = {k: _read(os.path.join(SYNC_DIR, k)) for k in ("checked", "last_new", "lane_mi")}

  def _text(self, font, s, x, y, size, col=rl.WHITE):
    rl.draw_text_ex(font, s, rl.Vector2(x, y), size, 0, col)

  def _render(self, rect: rl.Rectangle):
    self._refresh()
    now = time.time()
    rl.draw_rectangle_rounded(rect, 0.025, 10, BG)
    x, y = rect.x + 80, rect.y + 70
    self._text(self.bold, "Last Drive", x, y, 75)
    s = self.stats
    if not s:
      self._text(self.normal, "No drive recorded yet.", x, y + 120, 52, GREY)
    else:
      self._text(self.normal, _when(s.get("end", now), now), x, y + 100, 46, GREY)
      mi, mins = s.get("dist_m", 0) / 1609.34, s.get("time_s", 0) / 60
      dur = f"{int(mins)} min" if mins < 60 else f"{int(mins // 60)} h {int(mins % 60)} min"
      self._text(self.semi, f"{mi:.1f} mi  in  {dur}", x, y + 165, 64)
      tt = max(s.get("time_s", 0), 1)
      steer, cruise = 100 * s.get("lat_s", 0) / tt, 100 * s.get("long_s", 0) / tt
      for i, (label, val, col) in enumerate((("Steering engaged", steer, GREEN), ("Cruise engaged", cruise, BLUE))):
        yy = y + 265 + i * 66
        self._text(self.normal, label, x, yy, 46, GREY)
        self._text(self.semi, f"{val:.0f}%", x + 420, yy - 4, 54, col)

    # home server sync
    ly = rect.y + rect.height - 230
    rl.draw_line_ex(rl.Vector2(x, ly), rl.Vector2(rect.x + rect.width - 80, ly), 2, rl.Color(80, 80, 80, 255))
    self._text(self.semi, "Home Server", x, ly + 28, 46)
    sy = self.sync
    if sy.get("last_new"):
      line1 = f"Last drive synced {_ago(sy['last_new'], now)}"
    elif sy.get("checked"):
      line1 = "No new drives to sync"
    else:
      line1 = "Not synced yet"
    self._text(self.normal, line1, x, ly + 95, 44, GREY)
    if sy.get("lane_mi") is not None:
      self._text(self.normal, f"Road learned: {int(sy['lane_mi'])} mi", x, ly + 150, 44, GREY)
    if sy.get("checked"):   # small, top right of the section
      t = f"checked {_ago(sy['checked'], now)}"
      tw = measure_text_cached(self.normal, t, 36).x
      self._text(self.normal, t, rect.x + rect.width - 80 - tw, ly + 36, 36, rl.Color(130, 130, 130, 255))
