"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import os
from enum import Enum, IntEnum

from cereal import messaging, custom
from openpilot.common.params import Params
from openpilot.sunnypilot.sunnylink.sunnylink_state import SunnylinkState
from openpilot.system.ui.lib.application import gui_app

# LOCAL PATCH (sickopilot, 2026-12-03): driving-screen options + onroad brightness ported from sunnypilot v2026.002.004.
# Options that have no param key in this build are flag files (same dir as the Matt Menu flags).
FLAG_DIR = os.getenv("SP_FLAG_DIR", "/data/panda_fw")
ONROAD_BRIGHTNESS_TIMER_PAUSED = -1
ONROAD_BRIGHTNESS_TIMER_VALUES = {0: 3, 1: 5, 2: 7, 3: 10, 4: 15, 5: 30, **{i: (i - 5) * 60 for i in range(6, 16)}}


class OnroadBrightness(IntEnum):
  AUTO = 0
  AUTO_DARK = 1
  SCREEN_OFF = 2  # 3..22 = 5..100 %


class OnroadTimerStatus(Enum):
  NONE = 0
  PAUSE = 1
  RESUME = 2


def _flag(name: str) -> bool:
  return os.path.exists(os.path.join(FLAG_DIR, name))


class UIStateSP:
  def __init__(self):
    self.params = Params()
    self.sm_services_ext = [
      "modelManagerSP", "selfdriveStateSP", "longitudinalPlanSP", "backupManagerSP",
      "gpsLocation", "liveTorqueParameters", "carStateSP", "liveMapDataSP", "carParamsSP", "liveDelay",
      "navInstruction", "navRoute",  # LOCAL PATCH: offline navigation
      "liveTracks",  # LOCAL PATCH: adjacent-lane speeds (raw radar tracks, display only)
    ]

    self.sunnylink_state = SunnylinkState()

    self.blindspot: bool = False
    self.chevron_metrics: int = 0
    self.custom_interactive_timeout: int = 0
    self.developer_ui = None
    self.hide_v_ego_ui: bool = False
    self.onroad_brightness: int = 0
    self.onroad_brightness_timer: int = 0
    self.onroad_brightness_timer_param: int = 15
    self.rainbow_path: bool = False
    self.road_name_toggle: bool = False
    self.rocket_fuel: bool = False
    self.standstill_timer: bool = False
    self.torque_bar: bool = False
    self.turn_signals: bool = False
    self.adjacent_speeds: bool = True
    self._sp_initialized: bool = False

  def update(self) -> None:
    # self.sunnylink_state.start()  # LOCAL PATCH (sickopilot): sunnylink removed, don't poll its servers
    pass

  def update_params(self) -> None:
    CP_SP_bytes = self.params.get("CarParamsSPPersistent")
    if CP_SP_bytes is not None:
      self.CP_SP = messaging.log_from_bytes(CP_SP_bytes, custom.CarParamsSP)
    self.sunnylink_enabled = self.params.get_bool("SunnylinkEnabled")
    self.developer_ui = self.params.get("DevUIInfo")
    try:
      self.blindspot = self.params.get_bool("BlindSpot")
      ci = self.params.get("ChevronInfo")
      if ci is None:  # never set: default to lead-car speed (user choice 2026-12-03); stock default would be All
        self.params.put("ChevronInfo", 2)
        ci = 2
      self.chevron_metrics = ci
      self.custom_interactive_timeout = self.params.get("InteractivityTimeout") or 0
      self.hide_v_ego_ui = self.params.get_bool("HideVEgoUI")
      self.onroad_brightness = int(self.params.get("OnroadScreenOffBrightness") or 0)
      timer = self.params.get("OnroadScreenOffTimer")
      self.onroad_brightness_timer_param = int(timer) if timer is not None else 15
      self.rainbow_path = self.params.get_bool("RainbowMode")
      self.standstill_timer = self.params.get_bool("StandstillTimer")
      self.turn_signals = self.params.get_bool("ShowTurnSignals")
      self.road_name_toggle = _flag("road_name")
      self.rocket_fuel = _flag("accel_bar")
      self.torque_bar = _flag("steering_arc")
      self.adjacent_speeds = not _flag("adjacent_speeds_off")  # on unless switched off
    except Exception:
      pass  # never let a bad param break the UI
    if not self._sp_initialized:
      self._sp_initialized = True
      self.reset_onroad_sleep_timer()

  # --- onroad brightness (ported) ---
  def onroad_brightness_handle_alerts(self, _ui_state, alert):
    if _ui_state.sm.recv_frame["carState"] < _ui_state.started_frame:
      return
    has_alert = _ui_state.started and self.onroad_brightness != OnroadBrightness.AUTO and alert is not None
    if not has_alert and self.onroad_brightness_timer > 0:
      self.onroad_brightness_timer -= 1
    if has_alert:
      self.reset_onroad_sleep_timer()

  def reset_onroad_sleep_timer(self, timer_status: OnroadTimerStatus = OnroadTimerStatus.NONE) -> None:
    if timer_status == OnroadTimerStatus.PAUSE and self.onroad_brightness_timer != ONROAD_BRIGHTNESS_TIMER_PAUSED:
      self.onroad_brightness_timer = ONROAD_BRIGHTNESS_TIMER_PAUSED
    elif (self.onroad_brightness_timer_param >= 0 and self.onroad_brightness != OnroadBrightness.AUTO and
          self.onroad_brightness_timer != ONROAD_BRIGHTNESS_TIMER_PAUSED) or timer_status == OnroadTimerStatus.RESUME:
      if self.onroad_brightness == OnroadBrightness.AUTO_DARK:
        self.onroad_brightness_timer = 15 * gui_app.target_fps
      else:
        self.onroad_brightness_timer = self.onroad_brightness_timer_param * gui_app.target_fps

  @property
  def onroad_brightness_timer_expired(self) -> bool:
    return self.onroad_brightness != OnroadBrightness.AUTO and self.onroad_brightness_timer == 0


class DeviceSP:
  """Ported from sunnypilot v2026.002.004 (onroad brightness)."""
  @staticmethod
  def set_onroad_brightness(_ui_state, awake: bool, cur_brightness: float) -> float:
    if not awake or not _ui_state.started:
      return cur_brightness
    if _ui_state.onroad_brightness_timer != 0:
      if _ui_state.onroad_brightness == OnroadBrightness.AUTO_DARK:
        return max(30.0, cur_brightness)
      return cur_brightness
    if _ui_state.onroad_brightness in (OnroadBrightness.AUTO, OnroadBrightness.AUTO_DARK):
      return cur_brightness
    if _ui_state.onroad_brightness == OnroadBrightness.SCREEN_OFF:
      return 0.0
    return float((_ui_state.onroad_brightness - 2) * 5)

  @staticmethod
  def set_min_onroad_brightness(_ui_state, min_brightness: int) -> int:
    return 10 if _ui_state.onroad_brightness == OnroadBrightness.AUTO_DARK else min_brightness

  @staticmethod
  def wake_from_dimmed_onroad_brightness(_ui_state, evs) -> None:
    if _ui_state.started and (_ui_state.onroad_brightness_timer_expired or _ui_state.onroad_brightness == OnroadBrightness.AUTO_DARK):
      if any(ev.left_down for ev in evs):
        if _ui_state.onroad_brightness_timer_expired:
          gui_app.mouse_events.clear()  # first tap only wakes the screen
        _ui_state.reset_onroad_sleep_timer()
