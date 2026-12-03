"""
LOCAL PATCH (sickopilot, 2026-12-03): round magnifying-glass button (home + driving screen) that opens
Settings > Navigation with the destination keyboard already up.

MainLayout registers the handler with set_handler(); the buttons just call request().
"""
import math
from collections.abc import Callable

import pyray as rl

from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.widgets import Widget

_handler: Callable[[], None] | None = None


def set_handler(fn: Callable[[], None]) -> None:
  global _handler
  _handler = fn


def request() -> None:
  if _handler is not None:
    _handler()


def search_allowed() -> bool:
  """Typing is only allowed parked/stopped (same rule as the Navigation page)."""
  return ui_state.is_offroad() or ui_state.sm["carState"].vEgo < 0.5


class SearchButton(Widget):
  def __init__(self, size: int, bg: rl.Color = rl.Color(0, 0, 0, 166)):
    super().__init__()
    self._size = size
    self._bg = bg
    self.set_rect(rl.Rectangle(0, 0, size, size))
    self.set_enabled(search_allowed)
    self.set_click_callback(request)

  def set_position(self, x: float, y: float) -> None:
    self.set_rect(rl.Rectangle(x, y, self._size, self._size))

  def _render(self, _):
    r = self._rect
    cx, cy, rad = r.x + r.width / 2, r.y + r.height / 2, r.width / 2
    rl.draw_circle(int(cx), int(cy), rad, self._bg)
    if self.is_pressed:
      rl.draw_circle(int(cx), int(cy), rad, rl.Color(255, 255, 255, 40))
    col = rl.Color(255, 255, 255, 255 if self.enabled else 90)

    # magnifying glass: lens ring up-left of centre, handle towards bottom-right
    s = r.width / 100.0
    lens_c = rl.Vector2(cx - 7 * s, cy - 7 * s)
    lens_r, thick = 20 * s, 6.5 * s
    rl.draw_ring(lens_c, lens_r - thick / 2, lens_r + thick / 2, 0, 360, 48, col)
    a = math.radians(45)
    start = rl.Vector2(lens_c.x + math.cos(a) * (lens_r + thick / 2 - 1), lens_c.y + math.sin(a) * (lens_r + thick / 2 - 1))
    end = rl.Vector2(lens_c.x + math.cos(a) * (lens_r + 19 * s), lens_c.y + math.sin(a) * (lens_r + 19 * s))
    rl.draw_line_ex(start, end, 9 * s, col)
    rl.draw_circle_v(end, 4.5 * s, col)  # rounded handle end
