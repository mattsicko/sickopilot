"""
LOCAL PATCH (sickopilot, 2026-12-03): round magnifying-glass button (home + driving screen) that opens
Settings > Navigation with the destination keyboard already up.

MainLayout registers the handler with set_handler(); the buttons just call request().
"""
import math
import time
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


class WhereToCard(Widget):
  """LOCAL PATCH: home-screen card (replaces the comma prime ad): tap to search a destination; shows the active route."""
  BG = rl.Color(51, 51, 51, 255)

  def __init__(self):
    super().__init__()
    self._status: dict = {}
    self._last_poll = 0.0
    self._polling = False
    self._icon = SearchButton(150, bg=rl.Color(70, 91, 234, 255))
    self._icon.set_click_callback(request)
    self.set_click_callback(request)

  def _poll(self):
    import json, urllib.request
    try:
      self._status = json.loads(urllib.request.urlopen("http://127.0.0.1:8082/api/status", timeout=2).read())
    except Exception:
      self._status = {}
    self._polling = False

  def _status_text(self) -> str:
    s = self._status
    if not s:
      return "Offline navigation is installing or not running yet."
    st, label = s.get("state"), s.get("label", "")
    if st in ("navigating", "rerouting"):
      rem = s.get("remaining_m")
      extra = f" - {rem / 1609.34:.1f} mi, {int(s.get('eta_s', 0) // 60)} min" if rem is not None else ""
      return f"Navigating to {label}{extra}"
    if st == "routing":
      return f"Routing to {label}..."
    return "Search an address, business or town. Works offline."

  def _render(self, rect: rl.Rectangle):
    import threading
    from openpilot.system.ui.lib.application import gui_app, FontWeight
    from openpilot.system.ui.lib.wrap_text import wrap_text
    now = time.monotonic()
    if now - self._last_poll > 3.0 and not self._polling:
      self._last_poll, self._polling = now, True
      threading.Thread(target=self._poll, daemon=True).start()

    rl.draw_rectangle_rounded(rect, 0.025, 10, self.BG)
    if self.is_pressed:
      rl.draw_rectangle_rounded(rect, 0.025, 10, rl.Color(255, 255, 255, 20))
    x, y, w = rect.x + 80, rect.y + 90, rect.width - 160
    bold, normal = gui_app.font(FontWeight.BOLD), gui_app.font(FontWeight.NORMAL)
    rl.draw_text_ex(bold, "Where to?", rl.Vector2(x, y), 75, 0, rl.WHITE)
    lines = wrap_text(normal, self._status_text(), 56, int(w))
    for i, line in enumerate(lines[:4]):
      rl.draw_text_ex(normal, line, rl.Vector2(x, y + 130 + i * 68), 56, 0, rl.Color(200, 200, 200, 255))
    self._icon.set_position(rect.x + rect.width - 80 - 150, rect.y + rect.height - 80 - 150)
    self._icon.render()
