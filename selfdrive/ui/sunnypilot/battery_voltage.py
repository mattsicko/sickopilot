"""
LOCAL PATCH (sickopilot, 2026-12-04): car battery voltage chip for the home screen header (offroad).

Source: peripheralState.voltage (mV) from the panda, i.e. the 12 V supply at the harness = the car battery
(a small cable drop of ~0.05 V is possible). Shown to 0.01 V with a colour for resting-battery health:
  car off:  >= 12.4 V green (good), 12.0-12.4 V yellow (getting low), < 12.0 V red (low), > 13.5 V blue (charging).
  driving (running=True, driving screen): >= 12.8 V blue (charging normally), 12.4-12.8 yellow, < 12.4 red.
SP_BATT_PREVIEW_MV overrides the reading (desktop preview).
"""
import os
import time

import pyray as rl
import cereal.messaging as messaging

from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached

FONT = 40
STALE_S = 5.0


def _color(v, running=False):
  if running:   # engine on: Toyota smart charging normally holds ~12.8-14.6 V
    if v >= 12.8:
      return rl.Color(60, 140, 255, 255)
    if v >= 12.4:
      return rl.Color(235, 200, 40, 255)
    return rl.Color(230, 60, 60, 255)
  if v > 13.5:
    return rl.Color(60, 140, 255, 255)
  if v >= 12.4:
    return rl.Color(40, 190, 95, 255)
  if v >= 12.0:
    return rl.Color(235, 200, 40, 255)
  return rl.Color(230, 60, 60, 255)


class BatteryVoltageChip:
  def __init__(self, height, bg=rl.Color(51, 51, 51, 255), font_size=FONT, running=False):
    self.h = height
    self.bg = bg
    self.fs = font_size
    self.running = running
    self.font = gui_app.font(FontWeight.MEDIUM)
    self.sm = messaging.SubMaster(["peripheralState"])
    self._preview = os.getenv("SP_BATT_PREVIEW_MV")
    self._volts = None
    self._t = 0.0

  def _update(self):
    if self._preview:
      self._volts = int(self._preview) / 1000.0
      return
    self.sm.update(0)
    if self.sm.updated["peripheralState"]:
      mv = self.sm["peripheralState"].voltage
      if mv > 1000:
        self._volts = mv / 1000.0
        self._t = time.monotonic()
    if self._volts is not None and time.monotonic() - self._t > STALE_S:
      self._volts = None

  def width(self):
    return self._w(self._text())

  def _text(self):
    return f"{self._volts:.2f} V" if self._volts is not None else "-- V"

  def _w(self, text):
    return measure_text_cached(self.font, text, self.fs).x + 100

  def render(self, x, y):
    """draws the chip at (x, y); returns its width."""
    self._update()
    text = self._text()
    w = self._w(text)
    r = rl.Rectangle(x, y, w, self.h)
    rl.draw_rectangle_rounded(r, 0.5, 10, self.bg)
    col = _color(self._volts, self.running) if self._volts is not None else rl.Color(150, 150, 150, 255)
    # battery icon: body + terminal, filled in the health colour
    bx, by, bw, bh = x + 22, y + self.h / 2 - 13, 40, 26
    rl.draw_rectangle_rounded_lines_ex(rl.Rectangle(bx, by, bw, bh), 0.25, 6, 3, rl.Color(230, 230, 230, 255))
    rl.draw_rectangle(int(bx + bw), int(by + 8), 5, 10, rl.Color(230, 230, 230, 255))
    rl.draw_rectangle_rounded(rl.Rectangle(bx + 5, by + 5, bw - 10, bh - 10), 0.2, 4, col)
    sz = measure_text_cached(self.font, text, self.fs)
    rl.draw_text_ex(self.font, text, rl.Vector2(bx + bw + 18, y + (self.h - sz.y) / 2), self.fs, 0, rl.WHITE)
    return w
