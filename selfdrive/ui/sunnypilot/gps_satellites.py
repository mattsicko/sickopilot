"""
LOCAL PATCH (sickopilot, 2026-12-04): GPS satellite count chip (driving screen, right side).

Source: gpsLocationExternal.satelliteCount (u-blox on the comma 3; gpsLocation from qcomgpsd as a fallback) = satellites
used in the current fix. Colour: >= 8 green, 4-7 yellow, < 4 or no fix red; no GPS data for 5 s -> grey "--".
The GPS only runs while driving (stock), so this is on the driving screen only.
SP_SATS_PREVIEW overrides the count (desktop preview).
LOCAL PATCH (2026-12-14, Matt): the GPS accuracy (horizontalAccuracy, m) is written under the count. Colour: < 3 m green
(= good enough for a one-drive bend recording, bendmem_core CLEAN_ACC), < 10 m yellow, else red. SP_ACC_PREVIEW overrides.
"""
import os
import time

import pyray as rl
import cereal.messaging as messaging

from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached

STALE_S = 5.0
WHITE = rl.Color(230, 230, 230, 255)
GREY = rl.Color(150, 150, 150, 255)


def _acc_color(acc):
  if acc < 3.0:
    return rl.Color(40, 190, 95, 255)
  if acc < 10.0:
    return rl.Color(235, 200, 40, 255)
  return rl.Color(230, 60, 60, 255)


def _color(n, fix):
  if not fix or n < 4:
    return rl.Color(230, 60, 60, 255)
  if n < 8:
    return rl.Color(235, 200, 40, 255)
  return rl.Color(40, 190, 95, 255)


class SatelliteChip:
  def __init__(self, height, bg=rl.Color(51, 51, 51, 255), font_size=40, acc_font_size=26):
    self.h = height
    self.bg = bg
    self.fs = font_size
    self.fs_acc = acc_font_size
    self.font = gui_app.font(FontWeight.MEDIUM)
    self.sm = messaging.SubMaster(["gpsLocationExternal", "gpsLocation"])
    self._preview = os.getenv("SP_SATS_PREVIEW")
    self._acc_preview = os.getenv("SP_ACC_PREVIEW")
    self.count = None
    self.fix = False
    self.acc = None
    self._t = 0.0

  def _update(self):
    if self._preview:
      self.count, self.fix = int(self._preview), int(self._preview) >= 4
      self.acc = float(self._acc_preview) if self._acc_preview else 2.4
      return
    self.sm.update(0)
    for svc in ("gpsLocationExternal", "gpsLocation"):
      if self.sm.updated[svc]:
        g = self.sm[svc]
        self.count, self.fix, self._t = int(g.satelliteCount), bool(g.hasFix), time.monotonic()
        self.acc = float(g.horizontalAccuracy) if g.hasFix else None
        break
    if self.count is not None and time.monotonic() - self._t > STALE_S:
      self.count = None
      self.acc = None

  def _text(self):
    return str(self.count) if self.count is not None else "--"

  def _acc_text(self):
    if self.acc is None or not (self.acc > 0):
      return "-- m"
    return f"{self.acc:.1f} m" if self.acc < 10 else f"{min(self.acc, 999):.0f} m"   # (no ± glyph in the UI font)

  def width(self):
    tw = max(measure_text_cached(self.font, self._text(), self.fs).x, measure_text_cached(self.font, self._acc_text(), self.fs_acc).x)
    return tw + 112

  def _icon(self, cx, cy, col):
    # satellite: body + two solar panels + antenna dish arc
    rl.draw_rectangle_pro(rl.Rectangle(cx, cy, 14, 14), rl.Vector2(7, 7), 45, col)
    for dx in (-15, 15):
      rl.draw_rectangle_pro(rl.Rectangle(cx + dx * 0.71, cy - dx * 0.71, 20, 9), rl.Vector2(10, 4.5), 45, col)
    rl.draw_ring(rl.Vector2(cx + 9, cy + 9), 8, 11, 0, 90, 12, WHITE)

  def render(self, x, y):
    """draws the chip at (x, y); returns its width."""
    self._update()
    text = self._text()
    w = self.width()
    rl.draw_rectangle_rounded(rl.Rectangle(x, y, w, self.h), 0.5, 10, self.bg)
    col = _color(self.count, self.fix) if self.count is not None else rl.Color(150, 150, 150, 255)
    self._icon(x + 44, y + self.h / 2 - 2, col)
    # count on top, GPS accuracy written beneath it
    acc = self._acc_text()
    sz = measure_text_cached(self.font, text, self.fs)
    sa = measure_text_cached(self.font, acc, self.fs_acc)
    top = y + (self.h - sz.y - sa.y + 4) / 2
    rl.draw_text_ex(self.font, text, rl.Vector2(x + 82, top), self.fs, 0, rl.WHITE)
    rl.draw_text_ex(self.font, acc, rl.Vector2(x + 82, top + sz.y - 4), self.fs_acc, 0,
                    _acc_color(self.acc) if self.acc is not None and self.acc > 0 else GREY)
    return w
