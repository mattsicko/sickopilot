"""
LOCAL PATCH (sickopilot, 2026-12-04): driving-screen "TURN xx mph" chip: the speed the curve model plans for the turn(s)
in the next ~8 s (map_curve.turn_speed, written to /dev/shm/sp_turn_speed by the planner), engaged or not.

Shown only when there is a turn worth knowing about: below 75 mph and no more than 10 mph above the current speed.
Amber when it is slower than you are going now (the car will slow / you should), white otherwise.
The arrow points the way the limiting bend turns (file "<m/s> L|R", 2026-12-05; plain "<m/s>" = right as before).
Drawn between the RECORDED ROAD / MAP / CAMERA pill and the battery chip (hud_renderer stacks them).
"""
import math
import os
import time

import pyray as rl

from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached

TURN_FILE = os.getenv("SP_TURN_SPEED_FILE", "/dev/shm/sp_turn_speed")
MPH = 0.44704
SHOW_MAX_MPH, SHOW_ABOVE_MPH = 75.0, 10.0
HOLD_S = 1.5          # keep showing this long after the turn drops out (no flicker)
TAU = 0.4             # s: display smoothing
H, FONT = 58, 40
AMBER = rl.Color(255, 170, 30, 255)
WHITE = rl.Color(235, 235, 235, 255)


class TurnSpeedChip:
  def __init__(self):
    self.font = gui_app.font(FontWeight.SEMI_BOLD)
    self.small = gui_app.font(FontWeight.NORMAL)
    self._raw = None
    self._dir = "R"        # arrow direction of the turn ahead ("L"/"R")
    self._shown = None     # smoothed mph being displayed
    self._t_read = 0.0
    self._t_seen = -1e9
    self._t_upd = time.monotonic()

  def update(self, v_ego):
    now = time.monotonic()
    if now - self._t_read >= 0.2:
      self._t_read = now
      try:
        with open(TURN_FILE) as f:
          parts = f.read().split()
        self._raw = float(parts[0]) / MPH if parts else None
        if len(parts) > 1 and parts[1] in ("L", "R"):   # which way the turn goes (2026-12-05); keep the last while shown
          self._dir = parts[1]
      except (OSError, ValueError):
        self._raw = None
    v_mph = v_ego / MPH
    wanted = self._raw is not None and self._raw < SHOW_MAX_MPH and self._raw < v_mph + SHOW_ABOVE_MPH
    dt, self._t_upd = now - self._t_upd, now
    if wanted:
      self._t_seen = now
      a = 1.0 - math.exp(-dt / TAU)
      self._shown = self._raw if self._shown is None else self._shown + a * (self._raw - self._shown)
    elif now - self._t_seen > HOLD_S:
      self._shown = None
    self.slower = self._shown is not None and self._shown < v_mph - 2.0

  @property
  def visible(self):
    return self._shown is not None

  def _icon(self, cx, cy, col):
    # road-sign style curve arrow: stem up, bending toward the turn, arrow head pointing that way
    if self._dir == "L":
      rl.draw_rectangle_rec(rl.Rectangle(cx + 7, cy - 2, 6, 18), col)
      rl.draw_ring(rl.Vector2(cx - 3, cy - 2), 10, 16, 270, 360, 12, col)
      rl.draw_triangle(rl.Vector2(cx - 3, cy - 21), rl.Vector2(cx - 15, cy - 12), rl.Vector2(cx - 3, cy - 3), col)
      return
    rl.draw_rectangle_rec(rl.Rectangle(cx - 13, cy - 2, 6, 18), col)
    rl.draw_ring(rl.Vector2(cx + 3, cy - 2), 10, 16, 180, 270, 12, col)
    rl.draw_triangle(rl.Vector2(cx + 3, cy - 21), rl.Vector2(cx + 3, cy - 3), rl.Vector2(cx + 15, cy - 12), col)

  def render(self, x, y):
    if self._shown is None:
      return 0
    col = AMBER if self.slower else WHITE
    label, num, unit = "TURN", f"{round(self._shown)}", "mph"
    lw = measure_text_cached(self.small, label, 34).x
    nw = measure_text_cached(self.font, num, FONT).x
    uw = measure_text_cached(self.small, unit, 30).x
    w = 58 + lw + 14 + nw + 8 + uw + 24
    r = rl.Rectangle(x, y, w, H)
    rl.draw_rectangle_rounded(r, 0.5, 10, rl.Color(0, 0, 0, 150))
    rl.draw_rectangle_rounded_lines_ex(r, 0.5, 10, 3, rl.Color(col.r, col.g, col.b, 200))
    self._icon(x + 32, y + H / 2, col)
    cx = x + 58
    rl.draw_text_ex(self.small, label, rl.Vector2(cx, y + (H - 34) / 2 + 1), 34, 0, rl.Color(200, 200, 200, 255))
    cx += lw + 14
    rl.draw_text_ex(self.font, num, rl.Vector2(cx, y + (H - FONT) / 2), FONT, 0, col)
    cx += nw + 8
    rl.draw_text_ex(self.small, unit, rl.Vector2(cx, y + (H - 30) / 2 + 4), 30, 0, rl.Color(200, 200, 200, 255))
    return w
