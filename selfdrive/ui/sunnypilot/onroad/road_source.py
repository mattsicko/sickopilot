"""
LOCAL PATCH (sickopilot, 2026-12-04): driving-screen indicator of where curve speed knowledge comes from.
2026-12-22 (Matt): now the name of the road you're on, at the top between the speed limit sign and the speed, with a
small dot after it: green = recorded road (bends learned from your own drives), red = not recorded yet (map lines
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

  def _fit(self, text: str, max_w: float):
    """largest font from FONT_MAX down to FONT_MIN that fits, then '...' at FONT_MIN"""
    for fs in range(FONT_MAX, FONT_MIN - 1, -2):
      sz = measure_text_cached(self.font, text, fs)
      if sz.x <= max_w:
        return text, fs, sz
    fs = FONT_MIN
    while len(text) > 3:
      text = text[:-1].rstrip()
      sz = measure_text_cached(self.font, text + "...", fs)
      if sz.x <= max_w:
        return text + "...", fs, sz
    return text, fs, measure_text_cached(self.font, text, fs)

  def render(self, x0: float, x1: float, cy: float):
    """centred in [x0, x1] (left: speed limit sign, right: current speed), vertically centred on cy"""
    if not self.road_name or x1 - x0 < 150:
      return
    color = DOT_COLOR.get(self.source)
    dot_w = (DOT_R * 2 + 16) if color is not None else 0
    text, fs, sz = self._fit(self.road_name, x1 - x0 - 2 * PAD - dot_w)
    w = sz.x + 2 * PAD + dot_w
    x = x0 + (x1 - x0 - w) / 2
    y = cy - H / 2
    rl.draw_rectangle_rounded(rl.Rectangle(x, y, w, H), 0.5, 10, rl.Color(0, 0, 0, 150))
    rl.draw_text_ex(self.font, text, rl.Vector2(x + PAD, cy - sz.y / 2), fs, 0, rl.Color(255, 255, 255, 235))
    if color is not None:
      cx = int(x + PAD + sz.x + 16 + DOT_R)
      rl.draw_circle(cx, int(cy), DOT_R + 2, rl.Color(0, 0, 0, 200))
      rl.draw_circle(cx, int(cy), DOT_R, color)
