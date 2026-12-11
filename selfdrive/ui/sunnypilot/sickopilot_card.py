"""
LOCAL PATCH (sickopilot, 2026-12-04): right-hand home-screen card (replaces the Chill/Experimental mode button and the
"Finish Setup" pairing card). What the comma does by itself between drives:

  Road memory      /data/sp_sync/learn.json (bendlearnd after every drive): miles of road learned, added by the
                   last drive, when
  Flagged moments  /data/sp_bookmarks.jsonl (flag button on the driving screen): flags of the latest drive;
                   /data/sp_sync/flags_home (written by sdr's commasync): how many of all flags reached home
  Fuel             /data/fuelscan/fuel_state.json (fuel_meter in card, 2026-12-06): tank % at the end of the last
                   drive (ECU reading at start - fuel burned), gallons, range, this tank's MPG (since the last fill-up)
  Lane keeping     /data/sp_sync/lane.json (bendlearnd steer_learn, 2026-12-11): last drive's typical / worst distance
                   from the lane centre while steering itself, bends where steering ran out (learned speed limits)
  Storage          free space on /data
Files are re-read every 5 s.
"""
import json
import os
import time

import pyray as rl

from openpilot.selfdrive.ui.sunnypilot.drive_summary import BG, GREY, GREEN, _ago, _read
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.widgets import Widget

SYNC_DIR = os.getenv("SP_SYNC_DIR", "/data/sp_sync")
BOOKMARK_FILE = os.getenv("SP_BOOKMARK_FILE", "/data/sp_bookmarks.jsonl")
DATA_DIR = os.getenv("SP_DATA_DIR", "/data")
FUEL_STATE = os.path.join(os.getenv("SP_FUEL_DIR", "/data/fuelscan"), "fuel_state.json")
RED = rl.Color(230, 80, 60, 255)
YELLOW = rl.Color(240, 190, 40, 255)
DIM = rl.Color(130, 130, 130, 255)
LINE = rl.Color(80, 80, 80, 255)


class SickopilotCard(Widget):
  def __init__(self):
    super().__init__()
    self.bold = gui_app.font(FontWeight.BOLD)
    self.semi = gui_app.font(FontWeight.SEMI_BOLD)
    self.normal = gui_app.font(FontWeight.NORMAL)
    self._t_read = -1e9
    self.learn = None
    self.flags_last = 0
    self.flags_total = 0
    self.flags_home = None
    self.free_gb = None
    self.fuel = None
    self.lane = None

  def _refresh(self):
    now = time.monotonic()
    if now - self._t_read < 5.0:
      return
    self._t_read = now
    try:
      with open(os.path.join(SYNC_DIR, "learn.json")) as f:
        self.learn = json.load(f)
    except (OSError, ValueError):
      self.learn = None
    try:
      with open(BOOKMARK_FILE) as f:
        rows = [json.loads(line) for line in f if line.strip()]
      self.flags_total = len(rows)
      last_route = rows[-1].get("route") if rows else None
      self.flags_last = sum(1 for r in rows if r.get("route") == last_route) if rows else 0
    except (OSError, ValueError):
      self.flags_total = self.flags_last = 0
    self.flags_home = _read(os.path.join(SYNC_DIR, "flags_home"), int)
    try:
      with open(FUEL_STATE) as f:
        self.fuel = json.load(f)
    except (OSError, ValueError):
      self.fuel = None
    try:
      with open(os.path.join(SYNC_DIR, "lane.json")) as f:
        self.lane = json.load(f)
    except (OSError, ValueError):
      self.lane = None
    try:
      st = os.statvfs(DATA_DIR)
      self.free_gb = st.f_bavail * st.f_frsize / 1e9
    except OSError:
      self.free_gb = None

  def _text(self, font, s, x, y, size, col=rl.WHITE):
    rl.draw_text_ex(font, s, rl.Vector2(x, y), size, 0, col)

  def _section(self, x, y, w, title, value, value_col, detail, first=False):
    if not first:
      rl.draw_line_ex(rl.Vector2(x, y - 14), rl.Vector2(x + w, y - 14), 2, LINE)
    # compact since the Fuel section made it four (2026-12-06): fits a ~175 px step with the divider 14 px above
    self._text(self.normal, title, x, y, 38, GREY)
    self._text(self.semi, value, x, y + 44, 52, value_col)
    if detail:
      self._text(self.normal, detail, x, y + 100, 34, DIM)

  def _render(self, rect: rl.Rectangle):
    self._refresh()
    now = time.time()
    rl.draw_rectangle_rounded(rect, 0.03, 10, BG)
    x, w = rect.x + 64, rect.width - 128
    self._text(self.bold, "sickopilot", x, rect.y + 52, 64)
    top = rect.y + 170
    step = (rect.height - 200) / 4

    # road memory (learned on the comma after every drive)
    ln = self.learn
    if ln:
      val = f"{ln.get('mi', 0):.0f} mi learned"
      add = ln.get("added_mi", 0)
      det = (f"+{add:.1f} mi from last drive, " if add >= 0.1 else "no new road last drive, ") + _ago(ln.get("t", now), now)
    else:
      lane = _read(os.path.join(SYNC_DIR, "lane_mi"))
      val = f"{lane:.0f} mi learned" if lane is not None else "nothing yet"
      det = "learns after every drive"
    self._section(x, top, w, "Road memory", val, rl.WHITE, det, first=True)

    # fuel (tank level at the end of the last drive)
    fu = self.fuel
    if fu and fu.get("level_pct") is not None:
      lvl = fu["level_pct"]
      col = RED if lvl < 12 else (YELLOW if lvl < 25 else rl.WHITE)
      val = f"{lvl:.0f}%  {fu.get('gal_left', 0):.1f} gal"
      det = f"~{fu['range_mi']:.0f} mi range" if fu.get("range_mi") is not None else ""
      if fu.get("tank_mpg"):
        det += f", this tank {fu['tank_mpg']:.1f} mpg"
    else:
      val, col, det = "no reading yet", rl.WHITE, "read from the engine at every start"
    self._section(x, top + step, w, "Fuel", val, col, det)

    # flagged moments
    if self.flags_last:
      val = f"{self.flags_last} flag{'s' if self.flags_last != 1 else ''} last drive"
      if self.flags_home is not None and self.flags_home >= self.flags_total:
        det, col = "at home, ready to review", GREEN
      else:
        det, col = "sent home when parked at home", YELLOW
    else:
      val, col, det = "none last drive", rl.WHITE, "tap the flag while driving"
    if self.free_gb is not None:   # storage folded in here (2026-12-11, Lane keeping took its section)
      det += f", {self.free_gb:.0f} GB free"
    self._section(x, top + 3 * step, w, "Flagged moments", val, col, det)

    # lane keeping (steer_learn after every drive)
    la = (self.lane or {}).get("last")
    if la:
      val = f"{la['typical_cm']} cm typical, {la['worst_cm']} worst"
      col = GREEN if la["worst_cm"] <= 40 else (YELLOW if la["worst_cm"] <= 60 else RED)
      nb = (self.lane or {}).get("bends_limited", 0)
      det = f"{nb} bend{'s' if nb != 1 else ''} slowed for steering" if nb else "no bends slowed for steering"
    else:
      val, col, det = "after the next drive", rl.WHITE, "how well it stays centred"
    self._section(x, top + 2 * step, w, "Lane keeping", val, col, det)
