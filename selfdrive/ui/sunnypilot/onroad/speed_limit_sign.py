"""
LOCAL PATCH (sickopilot, 2026-12-04): US-style speed limit sign next to the MAX box on the driving screen.

Value: longitudinalPlanSP.speedLimit.resolver (the car's sign camera and/or offline map, per Speed Limit Source in
settings; the resolver runs whatever Speed Limit Mode is set to). Shows the posted limit (no offset). If the current
reading drops out but a limit was seen on this road, keeps showing that one. Unknown -> dimmed "--".

Tap the sign (2026-12-05, Matt): turns "Drive at My Speed for Each Limit" (FLAG_DIR/limit_speed, same switch as
Settings > Cruise > Speed Limit) on/off. The tag under the sign always shows its state: green DRIVING xx / AUTO ON, grey
AUTO OFF. The planner picks the flag up within ~2 s; turning it off hands speed back to your MAX.
"""
import os
import time

import pyray as rl

from openpilot.common.constants import CV
from openpilot.selfdrive.ui.onroad.hud_renderer import UI_CONFIG
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

W = 170
GAP = 20
LIMIT_SPEED_FILE = os.getenv("SP_LIMIT_SPEED_FILE", "/dev/shm/sp_limit_speed")   # written by the planner (limit_speed)
FLAG_DIR = os.getenv("SP_FLAG_DIR", "/data/panda_fw")
LIMIT_FLAG = os.path.join(FLAG_DIR, "limit_speed")
TAP_DEBOUNCE_S = 0.8
GREEN, GREY = rl.Color(30, 160, 80, 235), rl.Color(90, 90, 90, 220)


class _SignTap(Widget):
  """invisible touch area over the sign: toggles the limit_speed flag"""
  def __init__(self):
    super().__init__()
    self._last = 0.0
    self.flash_until = 0.0

  def _render(self, rect):
    return None

  def _handle_mouse_release(self, _):
    super()._handle_mouse_release(_)
    now = time.monotonic()
    if now - self._last < TAP_DEBOUNCE_S or not os.path.isdir(FLAG_DIR):
      return
    self._last = now
    self.flash_until = now + 1.5
    try:
      if os.path.exists(LIMIT_FLAG):
        os.remove(LIMIT_FLAG)
      else:
        open(LIMIT_FLAG, "a").close()
    except OSError:
      pass


class SpeedLimitSign:
  def __init__(self):
    self.font_b = gui_app.font(FontWeight.BOLD)
    self.font_s = gui_app.font(FontWeight.SEMI_BOLD)
    self._drive_at = ""
    self._on = False
    self.tag_visible = False
    self._t_read = 0.0
    self._tap = _SignTap()

  @property
  def is_pressed(self) -> bool:
    return self._tap.is_pressed

  def _read_drive_at(self):
    now = time.monotonic()
    if now - self._t_read > 0.5:
      self._t_read = now
      try:
        with open(LIMIT_SPEED_FILE) as f:
          self._drive_at = f.read().strip()
      except OSError:
        self._drive_at = ""
      self._on = os.path.exists(LIMIT_FLAG)

  def _limit(self):
    sm = ui_state.sm
    if sm.recv_frame["longitudinalPlanSP"] < ui_state.started_frame:
      return None
    r = sm["longitudinalPlanSP"].speedLimit.resolver
    ms = r.speedLimit if (r.speedLimitValid and r.speedLimit > 0) else (r.speedLimitLast if r.speedLimitLastValid else 0.0)
    if ms <= 0:
      return None
    return ms * (CV.MS_TO_KPH if ui_state.is_metric else CV.MS_TO_MPH)

  def render(self, rect: rl.Rectangle):
    h = UI_CONFIG.set_speed_height
    x = rect.x + 60 + UI_CONFIG.set_speed_width_imperial + GAP
    y = rect.y + 45
    lim = self._limit()
    a = 255 if lim is not None else 110
    outer = rl.Rectangle(x, y, W, h)
    rl.draw_rectangle_rounded(outer, 0.2, 10, rl.Color(255, 255, 255, a))
    inner = rl.Rectangle(x + 9, y + 9, W - 18, h - 18)
    rl.draw_rectangle_rounded_lines_ex(inner, 0.18, 10, 5, rl.Color(0, 0, 0, a))
    black = rl.Color(0, 0, 0, a)
    for i, word in enumerate(("SPEED", "LIMIT")):
      sz = measure_text_cached(self.font_s, word, 34)
      rl.draw_text_ex(self.font_s, word, rl.Vector2(x + (W - sz.x) / 2, y + 22 + i * 34), 34, 0, black)
    txt = str(int(round(lim))) if lim is not None else "--"
    fs = 84 if len(txt) < 3 else 70
    sz = measure_text_cached(self.font_b, txt, fs)
    rl.draw_text_ex(self.font_b, txt, rl.Vector2(x + (W - sz.x) / 2, y + h - sz.y - 18), fs, 0, black)

    # "Drive at My Speed for Each Limit": tag with its state (tap the sign to switch it)
    if time.monotonic() < self._tap.flash_until:
      self._t_read = 0.0                       # just tapped: show the new state right away
    self._read_drive_at()
    self.tag_visible = os.path.isdir(FLAG_DIR)   # hud_renderer starts the chip stack below it
    if self.tag_visible:
      if self._on:
        tag, bg = (f"DRIVING {self._drive_at}" if (self._drive_at and lim is not None) else "AUTO ON"), GREEN
      else:
        tag, bg = "AUTO OFF", GREY
      fs = 32
      tsz = measure_text_cached(self.font_s, tag, fs)
      while tsz.x > W - 20 and fs > 20:
        fs -= 2
        tsz = measure_text_cached(self.font_s, tag, fs)
      r = rl.Rectangle(x, y + h + 12, W, 52)
      rl.draw_rectangle_rounded(r, 0.5, 10, bg)
      if time.monotonic() < self._tap.flash_until:
        rl.draw_rectangle_rounded_lines_ex(r, 0.5, 10, 4, rl.WHITE)
      rl.draw_text_ex(self.font_s, tag, rl.Vector2(r.x + (r.width - tsz.x) / 2, r.y + (52 - tsz.y) / 2), fs, 0, rl.WHITE)
    # touch area: the sign plus its tag
    self._tap.render(rl.Rectangle(x, y, W, h + (12 + 52 if self.tag_visible else 0)))
