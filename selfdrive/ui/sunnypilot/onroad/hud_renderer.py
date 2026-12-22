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
from openpilot.system.ui.lib.text_measure import measure_text_cached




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
    from openpilot.selfdrive.ui.sunnypilot.onroad.turn_speed import TurnSpeedChip
    self._turn = _try(TurnSpeedChip)  # LOCAL PATCH (2026-12-04): planned speed for the turn ahead
    from openpilot.selfdrive.ui.sunnypilot.battery_voltage import BatteryVoltageChip
    self._battery = _try(lambda: BatteryVoltageChip(58, bg=rl.Color(0, 0, 0, 150), running=True))  # LOCAL PATCH
    from openpilot.selfdrive.ui.sunnypilot.onroad.fuel_chip import FuelChip
    self._fuel = _try(lambda: FuelChip(58, bg=rl.Color(0, 0, 0, 150)))  # LOCAL PATCH (2026-12-06): tank %, range, tank mpg
    self._live_mpg = None   # live mpg chip removed from the driving screen (Matt, 2026-12-14)
    from openpilot.selfdrive.ui.sunnypilot.onroad.speed_limit_sign import SpeedLimitSign
    self._speed_limit = _try(SpeedLimitSign)  # LOCAL PATCH: posted speed limit next to MAX
    self._rocket_fuel = _try(RocketFuel)
    self._torque_bar = _try(lambda: TorqueBar(scale=3.0, always=True))
    self._broken: set[str] = set()
    # LOCAL PATCH (2026-12-04): GPS satellites under the experimental-mode button (search button removed - no navigation)
    from openpilot.selfdrive.ui.sunnypilot.gps_satellites import SatelliteChip
    self._sats = _try(lambda: SatelliteChip(84, bg=rl.Color(0, 0, 0, 150)))   # 2026-12-14: taller, GPS accuracy under the count
    # LOCAL PATCH (2026-12-04): flag button bottom right - marks a moment of the drive for later review
    from openpilot.selfdrive.ui.sunnypilot.onroad.flag_button import FlagButton
    self._flag = _try(FlagButton)

  def user_interacting(self) -> bool:   # LOCAL PATCH: a tap on the flag button must not toggle the sidebar
    return super().user_interacting() or bool(self._flag is not None and self._flag.is_pressed) or \
      bool(self._speed_limit is not None and getattr(self._speed_limit, "is_pressed", False))   # tap on speed limit sign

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
    if self._turn:
      self._safe("turn_speed", lambda: self._turn.update(float(ui_state.sm['carState'].vEgo)))
    if self._road_name and ui_state.road_name_toggle:
      self._safe("road_name", self._road_name.update)

  def _draw_road_name(self, rect: rl.Rectangle) -> None:
    """LOCAL PATCH (2026-12-22): between the speed limit sign (right of MAX) and the current speed number"""
    from openpilot.selfdrive.ui.onroad.hud_renderer import UI_CONFIG, FONT_SIZES
    from openpilot.selfdrive.ui.sunnypilot.onroad.speed_limit_sign import W as SIGN_W, GAP as SIGN_GAP
    x0 = rect.x + 60 + UI_CONFIG.set_speed_width_imperial + SIGN_GAP + SIGN_W + 24
    if ui_state.hide_v_ego_ui:
      x1 = rect.x + rect.width / 2 + 200   # speed hidden: may run past the middle
    else:
      sw = measure_text_cached(self._font_bold, str(round(self.speed)), FONT_SIZES.current_speed).x
      x1 = rect.x + rect.width / 2 - max(sw, 190) / 2 - 30
    self._road_source.render(x0, x1, rect.y + 45 + 100)

  def _draw_current_speed(self, rect: rl.Rectangle) -> None:
    if not ui_state.hide_v_ego_ui:
      super()._draw_current_speed(rect)

  def _render(self, rect: rl.Rectangle) -> None:
    super()._render(rect)

    if self._torque_bar and ui_state.torque_bar:
      bottom = 60 if ui_state.developer_ui in (DeveloperUiRenderer.DEV_UI_BOTTOM, DeveloperUiRenderer.DEV_UI_BOTH) else 0
      self._safe("steering_arc", lambda: self._torque_bar.render(rl.Rectangle(rect.x, rect.y, rect.width, rect.height - bottom)))

    self.developer_ui.render(rect)

    if self._road_name and ui_state.road_name_toggle and not (self._road_source and self._road_source.visible):
      self._safe("road_name", lambda: self._road_name.render(rect))
    if self._turn_signals and (ui_state.turn_signals or ui_state.blindspot):
      self._safe("turn_signals", lambda: self._turn_signals.render(rect))
    if self._circular_alerts:
      self._safe("circular_alerts", lambda: self._circular_alerts.render(rect))
    if self._speed_limit:
      self._safe("speed_limit", lambda: self._speed_limit.render(rect))
    # LOCAL PATCH: stack under the MAX box: curve-source pill, turn speed, battery voltage
    by = rect.y + 45 + 204 + 22
    if self._speed_limit and getattr(self._speed_limit, "tag_visible", False):
      by = rect.y + 45 + 204 + 12 + 52 + 16      # below the speed limit sign's DRIVING tag
    if self._road_source and self._road_source.visible:   # 2026-12-22: road name + recorded dot, top, left of the speed
      self._safe("road_source", lambda: self._draw_road_name(rect))
    if self._turn and self._turn.visible:
      y_turn = by
      self._safe("turn_speed", lambda: self._turn.render(rect.x + 60, y_turn))
      by += 58 + 14
    if self._battery:
      self._safe("battery", lambda: self._battery.render(rect.x + 60, by))
      by += 58 + 14
    if self._fuel and self._fuel.visible:
      y_fuel = by
      self._safe("fuel", lambda: self._fuel.render(rect.x + 60, y_fuel))
      by += 58 + 14
    if self._live_mpg and self._live_mpg.visible:
      y_live = by
      self._safe("live_mpg", lambda: self._live_mpg.render(rect.x + 60, y_live))
    if self._rocket_fuel and ui_state.rocket_fuel:
      self._safe("accel_bar", lambda: self._rocket_fuel.render(rect, ui_state.sm))
    if self._sats:  # right side, under the experimental-mode button
      def _draw_sats():
        w = self._sats.width()
        x = rect.x + rect.width - UI_CONFIG.border_size - UI_CONFIG.button_size / 2 - w / 2
        self._sats.render(x, rect.y + UI_CONFIG.border_size + UI_CONFIG.button_size + 24)
      self._safe("satellites", _draw_sats)
    if self._flag:
      def _draw_flag():
        self._flag.place(rect, UI_CONFIG.border_size)
        self._flag.render()
      self._safe("flag_button", _draw_flag)
