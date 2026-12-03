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

  def _draw_lead(self, lead_data, lead_vehicle, v_ego: float, rect: rl.Rectangle):
    """Draw lead vehicle status information (distance, speed, TTC)"""
    if not self.should_render():
      return

    d_rel = lead_data.dRel
    v_rel = lead_data.vRel

    if not lead_vehicle.chevron or len(lead_vehicle.chevron) < 2:
      return

    chevron_x = lead_vehicle.chevron[1][0]
    chevron_y = lead_vehicle.chevron[1][1]
    sz = np.clip((25 * 30) / (d_rel / 3 + 30), 15.0, 30.0) * 2.35

    text_lines = self._build_text_lines(d_rel, v_rel, v_ego)
    if not text_lines:
      return

    self._render_text_lines(text_lines, chevron_x, chevron_y, sz, rect)

  @staticmethod
  def _build_text_lines(d_rel: float, v_rel: float, v_ego: float) -> list[tuple[str, str]]:
    """(value, unit) per enabled metric. LOCAL PATCH: speeds in true speed, same as our speedometer."""
    try:
      from openpilot.selfdrive.ui.onroad.hud_renderer import TRUE_SPEED_FACTOR
    except Exception:
      TRUE_SPEED_FACTOR = 1.0
    opt = ui_state.chevron_metrics
    lines = []
    if opt in (ChevronOptions.SPEED_ONLY, ChevronOptions.ALL):
      mult = CV.MS_TO_KPH if ui_state.is_metric else CV.MS_TO_MPH
      lines.append((f"{max(0.0, (v_rel + v_ego) / TRUE_SPEED_FACTOR * mult):.0f}", "km/h" if ui_state.is_metric else "mph"))
    if opt in (ChevronOptions.DISTANCE_ONLY, ChevronOptions.ALL):
      val = max(0.0, d_rel) * (1.0 if ui_state.is_metric else 3.28084)
      lines.append((f"{val:.0f}", "m" if ui_state.is_metric else "ft"))
    if opt in (ChevronOptions.TTC_ONLY, ChevronOptions.ALL):
      val = (d_rel / v_ego) if (d_rel > 0 and v_ego > 0) else 0.0
      lines.append((f"{val:.1f}", "s") if 0 < val < 200 else ("---", ""))
    return lines

  def _render_text_lines(self, text_lines, chevron_x: float, chevron_y: float, sz: float, rect: rl.Rectangle):
    """LOCAL PATCH (sickopilot): readable badge - big bold number + small unit on a dark rounded pill."""
    if not hasattr(self, "_font_num"):
      self._font_num = gui_app.font(FontWeight.BOLD)
      self._font_unit = gui_app.font(FontWeight.SEMI_BOLD)
    num_size, unit_size, gap, pad_x, pad_y, spacing, margin = 80, 40, 10, 28, 8, 12, 20
    a = self._lead_status_alpha

    # measure every badge first so they can be stacked and kept on screen
    badges = []
    for value, unit in text_lines:
      nv = measure_text_cached(self._font_num, value, num_size, 0)
      uv = measure_text_cached(self._font_unit, unit, unit_size, 0) if unit else rl.Vector2(0, 0)
      w = nv.x + (gap + uv.x if unit else 0) + 2 * pad_x
      badges.append((value, unit, nv, uv, w, nv.y + 2 * pad_y))
    total_h = sum(b[5] for b in badges) + spacing * (len(badges) - 1)

    y = chevron_y + sz + 15
    if y + total_h > rect.y + rect.height - margin:  # no room below the chevron: put it above
      y = max(rect.y + margin, chevron_y - 15 - total_h)

    for value, unit, nv, uv, w, h in badges:
      x = float(np.clip(chevron_x - w / 2, rect.x + margin, rect.x + rect.width - w - margin))
      box = rl.Rectangle(x, y, w, h)
      rl.draw_rectangle_rounded(box, 0.5, 12, rl.Color(0, 0, 0, int(190 * a)))
      rl.draw_rectangle_rounded_lines_ex(box, 0.5, 12, 3, rl.Color(255, 255, 255, int(90 * a)))
      tx = x + pad_x
      rl.draw_text_ex(self._font_num, value, rl.Vector2(tx, y + pad_y), num_size, 0, rl.Color(255, 255, 255, int(255 * a)))
      if unit:  # unit sits on the number's baseline
        rl.draw_text_ex(self._font_unit, unit, rl.Vector2(tx + nv.x + gap, y + pad_y + nv.y - uv.y - 6), unit_size, 0,
                        rl.Color(255, 255, 255, int(200 * a)))
      y += h + spacing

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
      self._draw_lead(lead_one, lead_vehicles[0], v_ego, rect)

    if has_lead_two and lead_vehicles[1].chevron:
      d_rel_diff = abs(lead_one.dRel - lead_two.dRel) if has_lead_one else float('inf')
      if d_rel_diff > 3.0:
        self._draw_lead(lead_two, lead_vehicles[1], v_ego, rect)
