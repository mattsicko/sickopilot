"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

LOCAL PATCH (sickopilot, 2026-12-03): ported from sunnypilot v2026.002.004.
"""
import numpy as np

import pyray as rl
from openpilot.common.constants import CV
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached


# LOCAL PATCH (sickopilot): shared speed badge (lead car + adjacent lanes). Red when that car is slower than you.
SLOWER_ON, SLOWER_OFF = 0.45, 0.2   # m/s (~1.0 / 0.45 mph) slower than you -> red / back to white (hysteresis)
RED = (255, 72, 72)


def true_speed_factor() -> float:
  try:
    from openpilot.selfdrive.ui.onroad.hud_renderer import TRUE_SPEED_FACTOR
    return TRUE_SPEED_FACTOR
  except Exception:
    return 1.0


def is_slower(v_other: float, v_ego: float, was_red: bool) -> bool:
  return v_other < v_ego - (SLOWER_OFF if was_red else SLOWER_ON)


_fonts: dict = {}


def draw_badge(value: str, unit: str, cx: float, y: float, rect: rl.Rectangle, alpha: float = 1.0,
               red: bool = False, scale: float = 1.0, anchor_bottom: bool = False) -> float:
  """Big bold number + small unit on a dark rounded pill, centred on cx. Returns the badge height."""
  if not _fonts:
    _fonts["num"], _fonts["unit"] = gui_app.font(FontWeight.BOLD), gui_app.font(FontWeight.SEMI_BOLD)
  num_size, unit_size = 80 * scale, 40 * scale
  gap, pad_x, pad_y, margin = 10 * scale, 28 * scale, 8 * scale, 20
  nv = measure_text_cached(_fonts["num"], value, int(num_size), 0)
  uv = measure_text_cached(_fonts["unit"], unit, int(unit_size), 0) if unit else rl.Vector2(0, 0)
  w = nv.x + (gap + uv.x if unit else 0) + 2 * pad_x
  h = nv.y + 2 * pad_y
  if anchor_bottom:
    y -= h
  x = float(np.clip(cx - w / 2, rect.x + margin, rect.x + rect.width - w - margin))
  y = float(np.clip(y, rect.y + margin, rect.y + rect.height - h - margin))
  box = rl.Rectangle(x, y, w, h)
  col = RED if red else (255, 255, 255)
  rl.draw_rectangle_rounded(box, 0.5, 12, rl.Color(0, 0, 0, int(190 * alpha)))
  rl.draw_rectangle_rounded_lines_ex(box, 0.5, 12, max(2.0, 3 * scale), rl.Color(*col, int((170 if red else 90) * alpha)))
  rl.draw_text_ex(_fonts["num"], value, rl.Vector2(x + pad_x, y + pad_y), int(num_size), 0, rl.Color(*col, int(255 * alpha)))
  if unit:
    rl.draw_text_ex(_fonts["unit"], unit, rl.Vector2(x + pad_x + nv.x + gap, y + pad_y + nv.y - uv.y - 6 * scale), int(unit_size), 0,
                    rl.Color(*col, int(200 * alpha)))
  return h


class ChevronOptions:
  OFF = 0
  DISTANCE_ONLY = 1
  SPEED_ONLY = 2
  TTC_ONLY = 3
  ALL = 4


class ChevronMetrics:
  def __init__(self):
    self._lead_status_alpha: float = 0.0
    self._font = gui_app.font(FontWeight.SEMI_BOLD)

  def update_alpha(self, has_lead: bool):
    """Update the alpha value for fade in/out animation"""
    if not has_lead:
      self._lead_status_alpha = max(0.0, self._lead_status_alpha - 0.05)
    else:
      self._lead_status_alpha = min(1.0, self._lead_status_alpha + 0.1)

  def should_render(self) -> bool:
    """Check if dev UI should be rendered"""
    return ui_state.chevron_metrics != ChevronOptions.OFF and self._lead_status_alpha > 0.0

  def _draw_lead(self, lead_data, lead_vehicle, v_ego: float, rect: rl.Rectangle, slot: int = 0):
    """Draw lead vehicle badges (speed / distance / time) under its chevron."""
    if not self.should_render() or not lead_vehicle.chevron or len(lead_vehicle.chevron) < 2:
      return
    d_rel, v_rel = lead_data.dRel, lead_data.vRel
    chevron_x, chevron_y = lead_vehicle.chevron[1][0], lead_vehicle.chevron[1][1]
    sz = np.clip((25 * 30) / (d_rel / 3 + 30), 15.0, 30.0) * 2.35

    if not hasattr(self, "_red"):
      self._red = [False, False]
    v_lead = max(0.0, v_rel + v_ego)
    self._red[slot] = is_slower(v_lead, v_ego, self._red[slot]) and v_ego > 1.0

    opt, tsf = ui_state.chevron_metrics, true_speed_factor()
    lines = []  # (value, unit, red)
    if opt in (ChevronOptions.SPEED_ONLY, ChevronOptions.ALL):
      mult = CV.MS_TO_KPH if ui_state.is_metric else CV.MS_TO_MPH
      lines.append((f"{v_lead / tsf * mult:.0f}", "km/h" if ui_state.is_metric else "mph", self._red[slot]))
    if opt in (ChevronOptions.DISTANCE_ONLY, ChevronOptions.ALL):
      val = max(0.0, d_rel) * (1.0 if ui_state.is_metric else 3.28084)
      lines.append((f"{val:.0f}", "m" if ui_state.is_metric else "ft", False))
    if opt in (ChevronOptions.TTC_ONLY, ChevronOptions.ALL):
      val = (d_rel / v_ego) if (d_rel > 0 and v_ego > 0) else 0.0
      lines.append((f"{val:.1f}", "s", False) if 0 < val < 200 else ("---", "", False))
    if not lines:
      return

    spacing, line_h = 12, 104   # badge height at scale 1 (80 px bold digits + padding)
    total_h = len(lines) * line_h + spacing * (len(lines) - 1)
    y = chevron_y + sz + 15
    if y + total_h > rect.y + rect.height - 20:  # no room below the chevron: put it above
      y = max(rect.y + 20, chevron_y - 15 - total_h)
    for value, unit, red in lines:
      y += draw_badge(value, unit, chevron_x, y, rect, self._lead_status_alpha, red) + spacing

  def draw_lead_status(self, sm, radar_state, rect, lead_vehicles):
    lead_one = radar_state.leadOne
    lead_two = radar_state.leadTwo

    has_lead_one = lead_one.status if lead_one else False
    has_lead_two = lead_two.status if lead_two else False

    self.update_alpha(has_lead_one or has_lead_two)

    if not self.should_render():
      return

    v_ego = sm['carState'].vEgo

    if has_lead_one and lead_vehicles[0].chevron:
      self._draw_lead(lead_one, lead_vehicles[0], v_ego, rect, 0)

    if has_lead_two and lead_vehicles[1].chevron:
      d_rel_diff = abs(lead_one.dRel - lead_two.dRel) if has_lead_one else float('inf')
      if d_rel_diff > 3.0:
        self._draw_lead(lead_two, lead_vehicles[1], v_ego, rect, 1)
