"""
LOCAL PATCH (sickopilot, 2026-12-06): fuel chip on the driving screen (left stack, under the battery voltage).

  [pump]  62%  268 mi  30.4 mpg          tank level, range, this tank's MPG (since the last fill-up; resets at a fill-up)
  [gauge] 34 mpg  now                    live MPG over the last 5 s (LiveMpgChip); drawn infinity sign + "mpg" in fuel cut,
                                         "0.25 gal/h idle" when stopped (the fonts have no U+221E, so the sign is drawn)
Tank % = the engine ECU's reading at car start minus the fuel burned since; range = gallons left x running average
MPG (see sunnypilot/selfdrive/car/fuel_meter.py, which writes SHM_FILE once a second). Level colour: < 25 % yellow,
< 12 % red. Hidden while there is no data (other cars, meter off).
"""
import json
import os
import time

import math

import pyray as rl

from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached

SHM_FILE = os.getenv("SP_FUEL_SHM", "/dev/shm/sp_fuel")
STALE_S = 5.0
FONT = 40
SMALL = 30
WHITE = rl.Color(255, 255, 255, 255)
DIM = rl.Color(170, 170, 170, 255)
YELLOW = rl.Color(235, 200, 40, 255)
RED = rl.Color(230, 60, 60, 255)
INF = "\u221e"                     # placeholder part: drawn, not typed
INF_W = 52


class FuelChip:
  def __init__(self, height=58, bg=rl.Color(0, 0, 0, 150)):
    self.h = height
    self.bg = bg
    self.font = gui_app.font(FontWeight.MEDIUM)
    self.small = gui_app.font(FontWeight.NORMAL)
    self.data = None
    self._t_read = 0.0

  def _refresh(self):
    now = time.monotonic()
    if now - self._t_read < 1.0:
      return
    self._t_read = now
    try:
      with open(SHM_FILE) as f:
        d = json.load(f)
      self.data = d if time.time() - d.get("t", 0) < STALE_S or os.getenv("SP_FUEL_PREVIEW") else None
    except (OSError, ValueError):
      self.data = None

  @property
  def visible(self):
    self._refresh()
    return self.data is not None

  def _parts(self):
    d = self.data
    lvl = d.get("level_pct")
    parts = []
    if lvl is not None:
      col = RED if lvl < 12 else (YELLOW if lvl < 25 else WHITE)
      parts.append((self.font, FONT, f"{lvl:.0f}%", col))
      if d.get("range_mi") is not None:
        parts.append((self.font, FONT, f"{d['range_mi']:.0f} mi", WHITE))
    mpg = d.get("tank_mpg")
    parts.append((self.small, SMALL, f"{mpg:.1f} mpg tank" if mpg is not None else "-- mpg tank", DIM))
    return parts

  def _icon(self, x, y):
    # pump: body, window, hose
    ix, iy = x + 22, y + self.h / 2 - 16
    ico = rl.Color(230, 230, 230, 255)
    rl.draw_rectangle_rounded_lines_ex(rl.Rectangle(ix, iy, 22, 32), 0.2, 4, 3, ico)
    rl.draw_rectangle(int(ix + 5), int(iy + 5), 12, 9, ico)
    rl.draw_line_ex(rl.Vector2(ix + 22, iy + 8), rl.Vector2(ix + 30, iy + 14), 3, ico)
    rl.draw_line_ex(rl.Vector2(ix + 30, iy + 14), rl.Vector2(ix + 30, iy + 28), 3, ico)

  def render(self, x, y):
    """draws the chip at (x, y); returns its width (0 when hidden)."""
    if not self.visible:
      return 0
    parts = self._parts()
    gap = 22
    widths = [INF_W if s == INF else measure_text_cached(f, s, fs).x for f, fs, s, _ in parts]
    w = 22 + 34 + 20 + sum(widths) + gap * (len(parts) - 1) + 24
    rl.draw_rectangle_rounded(rl.Rectangle(x, y, w, self.h), 0.5, 10, self.bg)
    self._icon(x, y)
    tx = x + 22 + 34 + 20
    for (f, fs, s, col), tw in zip(parts, widths):
      if s == INF:
        self._draw_infinity(tx, y + self.h / 2, tw, col)
        tx += tw + 10
        continue
      sz = measure_text_cached(f, s, fs)
      rl.draw_text_ex(f, s, rl.Vector2(tx, y + (self.h - sz.y) / 2), fs, 0, col)
      tx += tw + gap
    return w

  @staticmethod
  def _draw_infinity(x, cy, w, col):
    """lemniscate of Bernoulli, w wide, centred vertically on cy"""
    a = w / 2.0
    pts = []
    for i in range(65):
      t = i / 64.0 * 2.0 * math.pi
      d = 1.0 + math.sin(t) ** 2
      pts.append(rl.Vector2(x + a + a * math.cos(t) / d, cy + a * 1.25 * math.sin(t) * math.cos(t) / d))
    for p0, p1 in zip(pts, pts[1:]):
      rl.draw_line_ex(p0, p1, 5, col)


GREEN = rl.Color(70, 200, 110, 255)


class LiveMpgChip(FuelChip):
  """live MPG over the last 5 s, separate from the tank chip"""

  def _parts(self):
    d = self.data
    inst = d.get("inst_mpg")
    if not d.get("moving", True):
      gph = d.get("gph")
      if gph is None:
        return [(self.font, FONT, "idle", DIM)]
      return [(self.font, FONT, f"{gph:.2f} gal/h", WHITE), (self.small, SMALL, "idle", DIM)]
    if inst is None:
      return [(self.font, FONT, INF, GREEN), (self.font, FONT, "mpg", GREEN), (self.small, SMALL, "coast", DIM)]
    col = GREEN if inst >= 35 else (WHITE if inst >= 20 else YELLOW)
    return [(self.font, FONT, f"{inst:.0f} mpg", col), (self.small, SMALL, "now", DIM)]

  def _icon(self, x, y):
    # gauge: arc + needle
    cx, cy = x + 22 + 16, y + self.h / 2 + 8
    ico = rl.Color(230, 230, 230, 255)
    rl.draw_ring(rl.Vector2(cx, cy), 13, 16, 180, 360, 24, ico)
    rl.draw_line_ex(rl.Vector2(cx, cy), rl.Vector2(cx + 9, cy - 11), 3, ico)
    rl.draw_circle(int(cx), int(cy), 3, ico)
