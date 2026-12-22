"""
LOCAL PATCH (sickopilot, 2026-12-04): driving-screen indicator of where curve speed knowledge comes from.
2026-12-22 (Matt): now the name of the road you're on, at the top between the speed limit sign and the speed, with a
small dot after it (long names wrap onto more lines): green = recorded road (bends learned from your own
drives), red = not recorded yet (map lines
only). No road match / no GPS / feature off: the name alone. No road name from the map: hidden.

Recorded/map comes from /dev/shm/sp_road_source (written by the planner's map_curve controller, see
map_curve.publish_source); the name from liveMapDataSP.roadName.
"""
import os
import time

import pyray as rl

from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached

SOURCE_FILE = os.getenv("SP_ROAD_SOURCE_FILE", "/dev/shm/sp_road_source")
DOT_COLOR = {
  "recorded": rl.Color(40, 200, 95, 255),
  "map": rl.Color(235, 60, 50, 255),
}
FONT_MAX = 50
FONT_MIN = 36
H = 70
DOT_R = 12
PAD = 24
MAX_LINES = 4


def pretty_name(name: str) -> str:
  """'NY 66;CR 9' -> 'NY 66 / CR 9'"""
  parts = [p.strip() for p in (name or "").split(";") if p.strip()]
  return " / ".join(dict.fromkeys(parts))


class RoadSourceIndicator:
  def __init__(self):
    self.font = gui_app.font(FontWeight.SEMI_BOLD)
    self.source = "off"
    self.road_name = ""
    self._last_read = 0.0

  @property
  def visible(self) -> bool:
    return bool(self.road_name)

  def update(self):
    sm = ui_state.sm
    if sm.updated["liveMapDataSP"]:
      self.road_name = pretty_name(sm["liveMapDataSP"].roadName)
    now = time.monotonic()
    if now - self._last_read < 0.5:
      return
    self._last_read = now
    try:
      with open(SOURCE_FILE) as f:
        self.source = f.read().strip()
    except OSError:
      self.source = "off"

  def _wrap(self, text: str, max_w: float):
    """2026-12-22 (Matt): long names wrap onto more lines instead of being cut off. Largest font from FONT_MAX down
    to FONT_MIN that fits on one line; otherwise FONT_MIN, wrapped at spaces (a single too-long word is split)."""
    for fs in range(FONT_MAX, FONT_MIN - 1, -2):
      if measure_text_cached(self.font, text, fs).x <= max_w:
        return [text], fs
    fs, lines, cur = FONT_MIN, [], ""
    for word in text.split(" "):
      cand = (cur + " " + word).strip()
      if not cur or measure_text_cached(self.font, cand, fs).x <= max_w:
        cur = cand
      else:
        lines.append(cur)
        cur = word
      while measure_text_cached(self.font, cur, fs).x > max_w and len(cur) > 1:   # one word wider than the box
        cut = len(cur) - 1
        while cut > 1 and measure_text_cached(self.font, cur[:cut], fs).x > max_w:
          cut -= 1
        lines.append(cur[:cut])
        cur = cur[cut:]
    if cur:
      lines.append(cur)
    return lines[:MAX_LINES], fs

  def render(self, x0: float, x1: float, y_top: float):
    """centred in [x0, x1] (left: speed limit sign, right: current speed); first line centred on y_top + H / 2,
    further lines below"""
    if not self.road_name or x1 - x0 < 150:
      return
    color = DOT_COLOR.get(self.source)
    dot_w = (DOT_R * 2 + 16) if color is not None else 0
    lines, fs = self._wrap(self.road_name, x1 - x0 - 2 * PAD - dot_w)
    sizes = [measure_text_cached(self.font, ln, fs) for ln in lines]
    line_h = fs * 1.15
    text_w = max(sz.x for sz in sizes)
    w = text_w + 2 * PAD + dot_w
    h = H if len(lines) == 1 else line_h * len(lines) + (H - line_h)
    x = x0 + (x1 - x0 - w) / 2
    rl.draw_rectangle_rounded(rl.Rectangle(x, y_top, w, h), min(0.5, 35.0 / h), 10, rl.Color(0, 0, 0, 150))
    ty = y_top + (h - line_h * len(lines)) / 2
    for ln, sz in zip(lines, sizes):
      rl.draw_text_ex(self.font, ln, rl.Vector2(x + PAD, ty + (line_h - sz.y) / 2), fs, 0, rl.Color(255, 255, 255, 235))
      ty += line_h
    if color is not None:   # top right corner of the box, level with the first line (Matt, 2026-12-22)
      cx = int(x + w - PAD - DOT_R)
      cy = int(y_top + (h - line_h * len(lines)) / 2 + line_h / 2)
      rl.draw_circle(cx, cy, DOT_R + 2, rl.Color(0, 0, 0, 200))
      rl.draw_circle(cx, cy, DOT_R, color)
