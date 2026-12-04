"""
LOCAL PATCH (sickopilot, 2026-12-04): driving-screen indicator of where curve speed knowledge comes from.

Reads /dev/shm/sp_road_source (written by the planner's map_curve controller, see map_curve.publish_source):
  recorded -> green  "RECORDED ROAD"  (bends learned from your own drives)
  map      -> blue   "MAP"            (OpenStreetMap road lines + camera)
  camera   -> grey   "CAMERA"         (no road match / junction ahead: standard camera curve control)
  off / missing / highway -> hidden
Drawn as a small pill under the MAX speed box.
"""
import os
import time

import pyray as rl

from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached

SOURCE_FILE = os.getenv("SP_ROAD_SOURCE_FILE", "/dev/shm/sp_road_source")
STYLE = {
  "recorded": ("RECORDED ROAD", rl.Color(40, 190, 95, 255)),
  "map": ("MAP", rl.Color(60, 140, 255, 255)),
  "camera": ("CAMERA", rl.Color(150, 150, 150, 255)),
}
FONT = 40
H = 58


class RoadSourceIndicator:
  def __init__(self):
    self.font = gui_app.font(FontWeight.SEMI_BOLD)
    self.source = "off"
    self._last_read = 0.0

  def update(self):
    now = time.monotonic()
    if now - self._last_read < 0.5:
      return
    self._last_read = now
    try:
      with open(SOURCE_FILE) as f:
        self.source = f.read().strip()
    except OSError:
      self.source = "off"

  def render(self, rect: rl.Rectangle, y=None):
    style = STYLE.get(self.source)
    if style is None:
      return
    text, color = style
    sz = measure_text_cached(self.font, text, FONT)
    dot = 14
    w = sz.x + dot * 2 + 44
    x = rect.x + 60
    if y is None:
      y = rect.y + 45 + 204 + 22        # under the MAX box (see HudRenderer._draw_set_speed)
    r = rl.Rectangle(x, y, w, H)
    rl.draw_rectangle_rounded(r, 0.5, 10, rl.Color(0, 0, 0, 150))
    rl.draw_rectangle_rounded_lines_ex(r, 0.5, 10, 3, rl.Color(color.r, color.g, color.b, 200))
    rl.draw_circle(int(x + 22 + dot), int(y + H / 2), dot, color)
    rl.draw_text_ex(self.font, text, rl.Vector2(x + 22 + dot * 2 + 12, y + H / 2 - sz.y / 2), FONT, 0, rl.Color(255, 255, 255, 230))
