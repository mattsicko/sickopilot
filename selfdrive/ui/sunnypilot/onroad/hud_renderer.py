"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

LOCAL PATCH (sickopilot, 2026-12-03): driving-screen extras ported from sunnypilot v2026.002.004
(turn signals + blind spot, standstill timer / green-light circle, road name, acceleration bar, steering arc,
hide speedometer). Each extra is optional and wrapped so a failure only hides that extra.
"""
import pyray as rl

from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.ui.onroad.hud_renderer import HudRenderer, UI_CONFIG
from openpilot.selfdrive.ui.sunnypilot.onroad.developer_ui import DeveloperUiRenderer
from openpilot.selfdrive.ui.ui_state import ui_state


SEARCH_BTN_SIZE = 140


def _try(factory):
  try:
    return factory()
  except Exception:
    cloudlog.exception("sickopilot: onroad extra failed to load")
    return None


class HudRendererSP(HudRenderer):
  def __init__(self):
    super().__init__()
    self.developer_ui = DeveloperUiRenderer()

    from openpilot.selfdrive.ui.sunnypilot.onroad.turn_signal import TurnSignalController
    from openpilot.selfdrive.ui.sunnypilot.onroad.circular_alerts import CircularAlertsRenderer
    from openpilot.selfdrive.ui.sunnypilot.onroad.road_name import RoadNameRenderer
    from openpilot.selfdrive.ui.sunnypilot.onroad.rocket_fuel import RocketFuel
    from openpilot.selfdrive.ui.mici.onroad.torque_bar import TorqueBar
    self._turn_signals = _try(TurnSignalController)
    self._circular_alerts = _try(CircularAlertsRenderer)
    self._road_name = _try(RoadNameRenderer)
    from openpilot.selfdrive.ui.sunnypilot.onroad.road_source import RoadSourceIndicator
    self._road_source = _try(RoadSourceIndicator)  # LOCAL PATCH: recorded road / map / camera curve-speed source
    from openpilot.selfdrive.ui.sunnypilot.battery_voltage import BatteryVoltageChip
    self._battery = _try(lambda: BatteryVoltageChip(58, bg=rl.Color(0, 0, 0, 150), running=True))  # LOCAL PATCH
    self._rocket_fuel = _try(RocketFuel)
    self._torque_bar = _try(lambda: TorqueBar(scale=3.0, always=True))
    self._broken: set[str] = set()
    from openpilot.selfdrive.ui.sunnypilot.nav_search import SearchButton
    self._search_btn = _try(lambda: SearchButton(SEARCH_BTN_SIZE))

  def _safe(self, name, fn):
    if name in self._broken:
      return
    try:
      fn()
    except Exception:
      self._broken.add(name)  # disable this extra for the rest of the session, keep driving UI alive
      cloudlog.exception(f"sickopilot: onroad extra '{name}' disabled")

  def _update_state(self) -> None:
    super()._update_state()
    if ui_state.sm.recv_frame["carState"] < ui_state.started_frame:
      return
    if self._turn_signals and (ui_state.turn_signals or ui_state.blindspot):
      self._safe("turn_signals", self._turn_signals.update)
    if self._circular_alerts:
      self._safe("circular_alerts", self._circular_alerts.update)
    if self._road_source:
      self._safe("road_source", self._road_source.update)
    if self._road_name and ui_state.road_name_toggle:
      self._safe("road_name", self._road_name.update)

  def _draw_current_speed(self, rect: rl.Rectangle) -> None:
    if not ui_state.hide_v_ego_ui:
      super()._draw_current_speed(rect)

  def _render(self, rect: rl.Rectangle) -> None:
    super()._render(rect)

    if self._torque_bar and ui_state.torque_bar:
      bottom = 60 if ui_state.developer_ui in (DeveloperUiRenderer.DEV_UI_BOTTOM, DeveloperUiRenderer.DEV_UI_BOTH) else 0
      self._safe("steering_arc", lambda: self._torque_bar.render(rl.Rectangle(rect.x, rect.y, rect.width, rect.height - bottom)))

    self.developer_ui.render(rect)

    if self._road_name and ui_state.road_name_toggle:
      self._safe("road_name", lambda: self._road_name.render(rect))
    if self._turn_signals and (ui_state.turn_signals or ui_state.blindspot):
      self._safe("turn_signals", lambda: self._turn_signals.render(rect))
    if self._circular_alerts:
      self._safe("circular_alerts", lambda: self._circular_alerts.render(rect))
    if self._road_source:
      self._safe("road_source", lambda: self._road_source.render(rect))
    if self._battery:  # LOCAL PATCH: battery voltage under the MAX box / curve-source pill
      shown = bool(self._road_source) and self._road_source.source in ("recorded", "map", "camera")
      by = rect.y + 45 + 204 + 22 + ((58 + 14) if shown else 0)
      self._safe("battery", lambda: self._battery.render(rect.x + 60, by))
    if self._rocket_fuel and ui_state.rocket_fuel:
      self._safe("accel_bar", lambda: self._rocket_fuel.render(rect, ui_state.sm))
    if self._search_btn:  # LOCAL PATCH: destination search, left of the experimental-mode button
      x = rect.x + rect.width - UI_CONFIG.border_size - UI_CONFIG.button_size - 40 - SEARCH_BTN_SIZE
      y = rect.y + UI_CONFIG.border_size + (UI_CONFIG.button_size - SEARCH_BTN_SIZE) / 2
      self._search_btn.set_position(x, y)
      self._safe("search_button", self._search_btn.render)

  def user_interacting(self) -> bool:
    return super().user_interacting() or bool(self._search_btn and self._search_btn.is_pressed)
