"""
LOCAL PATCH (sickopilot, 2026-12-04): US-style speed limit sign next to the MAX box on the driving screen.

Value: longitudinalPlanSP.speedLimit.resolver (the car's sign camera and/or offline map, per Speed Limit Source in
settings; the resolver runs whatever Speed Limit Mode is set to). Shows the posted limit (no offset). If the current
reading drops out but a limit was seen on this road, keeps showing that one. Unknown -> dimmed "--".
"""
import os
import time

import pyray as rl

from openpilot.common.constants import CV
from openpilot.selfdrive.ui.onroad.hud_renderer import UI_CONFIG
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached

W = 170
GAP = 20
LIMIT_SPEED_FILE = os.getenv("SP_LIMIT_SPEED_FILE", "/dev/shm/sp_limit_speed")   # written by the planner (limit_speed)


class SpeedLimitSign:
  def __init__(self):
    self.font_b = gui_app.font(FontWeight.BOLD)
    self.font_s = gui_app.font(FontWeight.SEMI_BOLD)
    self._drive_at = ""
    self.tag_visible = False
    self._t_read = 0.0

  def _read_drive_at(self):
    now = time.monotonic()
    if now - self._t_read > 0.5:
      self._t_read = now
      try:
        with open(LIMIT_SPEED_FILE) as f:
          self._drive_at = f.read().strip()
      except OSError:
        self._drive_at = ""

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

    # "Drive at My Speed for Each Limit" active: green tag with the speed it's driving for this limit
    self._read_drive_at()
    self.tag_visible = bool(self._drive_at and lim is not None)   # hud_renderer starts the chip stack below it
    if self.tag_visible:
      tag = f"DRIVING {self._drive_at}"
      fs = 32
      tsz = measure_text_cached(self.font_s, tag, fs)
      while tsz.x > W - 20 and fs > 20:
        fs -= 2
        tsz = measure_text_cached(self.font_s, tag, fs)
      r = rl.Rectangle(x, y + h + 12, W, 52)
      rl.draw_rectangle_rounded(r, 0.5, 10, rl.Color(30, 160, 80, 235))
      rl.draw_text_ex(self.font_s, tag, rl.Vector2(r.x + (r.width - tsz.x) / 2, r.y + (52 - tsz.y) / 2), fs, 0, rl.WHITE)
