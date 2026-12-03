"""
LOCAL PATCH (2026-12-03): "Matt Menu" (quick settings) panel.

One organized page (group list -> per-group page, stock row/Back-button styling) for the sunnypilot settings whose own panels are empty stubs on this
branch (Steering, Cruise, Visuals, Display, ...). Everything is catalog-driven (CATALOG below):
  bool   -> toggle            enum -> segmented buttons (stores button index)
  map    -> -/+ stepper over a fixed list of stored values (value_map)
  range  -> -/+ stepper over min..max (optionally float x100)
  flag   -> toggle that creates/removes a flag file (local patches)
Settings that change driving behaviour are locked while onroad (same rule the old Qt panels used).
Only settings that are actually read by code on this branch are listed.
"""
import os
import pyray as rl

from openpilot.common.params import Params
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.sunnypilot.lib.styles import style
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.sunnypilot.widgets.list_view import toggle_item_sp, multiple_button_item_sp, option_item_sp, ListItemSP
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.list_view import ToggleAction, button_item
from openpilot.system.ui.widgets.scroller_tici import Scroller

FLAG_DIR = os.getenv("SP_FLAG_DIR", "/data/panda_fw")   # env override = desktop preview
LOCK_COLOR = rl.Color(255, 170, 60, 255)


def _mph(v): return f"{v} {'km/h' if ui_state.params.get_bool('IsMetric') else 'mph'}"


def _offroad_minutes(m):
  if m == 0:
    return "Always On"
  return f"{m // 60}h" if m >= 60 else f"{m}m"


def _speed_offset_label(v):
  t = int(ui_state.params.get("SpeedLimitOffsetType", return_default=True) or 0)
  return "-" if t == 0 else (f"{v}%" if t == 2 else f"{v:+d} " + ("km/h" if ui_state.params.get_bool("IsMetric") else "mph"))


_SP = "../../../sunnypilot/selfdrive/assets/offroad/"   # relative to selfdrive/assets/icons
SECTION_ICONS = {"Navigation": _SP + "icon_map.png", "Steering": "chffr_wheel.png", "Lane Change & Blinker": _SP + "icon_lateral.png",
                 "Cruise & Speed": _SP + "icon_vehicle.png", "Speed Limit": "speed_limit.png", "Alerts & Display": _SP + "icon_display.png",
                 "Device & Recording": _SP + "icon_home.png"}

ALC_TIMER = {0: -1, 1: 0, 2: 1, 3: 2, 4: 3, 5: 4, 6: 5}
ALC_LABELS = {-1: "Off", 0: "Nudge", 1: "Nudgeless", 2: "0.5 s", 3: "1 s", 4: "2 s", 5: "3 s"}
OFFROAD_MIN = {i: v for i, v in enumerate([0, 5, 10, 15, 30, 60, 120, 180, 300, 600, 1440, 1800])}
ACC_LONG = {1: 1, 2: 5, 3: 10}

# (section, [entries]); entry keys: kind, key, title, desc, onroad (allowed while driving), requires (param that must be on)
CATALOG = [
  ("Navigation", [
    dict(kind="flag", key="nav_map_enabled", title="Show Map While Navigating", onroad=True,
         desc="Split the driving screen (camera left, map right) while a route is active. Set destinations in the Navigation panel or on the phone page."),
  ]),
  ("Steering", [
    dict(kind="bool", key="Mads", title="MADS (Modular Assistive Driving)",
         desc="Steering can be engaged on its own with the LKAS/MADS button, independent of cruise."),
    dict(kind="bool", key="MadsMainCruiseAllowed", title="MADS: Toggle with Main Cruise", requires="Mads",
         desc="Turning on main cruise also turns on MADS steering. For cars without an LKAS button, disabling this prevents lateral engagement."),
    dict(kind="bool", key="MadsUnifiedEngagementMode", title="MADS: Unified Engagement Mode", requires="Mads",
         desc="Engage steering and cruise together when cruise is engaged. Steering then stays on until turned off with the MADS button or car off."),
    dict(kind="enum", key="MadsSteeringMode", title="MADS: Steering on Brake Pedal", requires="Mads",
         buttons=["Remain Active", "Pause", "Disengage"],
         desc="What lane centering does after you press the brake."),
    dict(kind="bool", key="NeuralNetworkLateralControl", title="Neural Network Lateral Control (NNLC)",
         desc="Car-specific neural-network steering feedforward (RAV4 TSS2 model). Restart the car after changing."),
    dict(kind="flag", key="nnlc_legacy_pid", title="NNLC: 0.10.1 Steering Gains (local fix)", requires="NeuralNetworkLateralControl",
         desc="Local fix 2026-12-03: use the old constant PID gains (kp 1.0, ki 0.3) with NNLC. 0.10.3 double-counts the low-speed gain, "
              "which made steering twitchy below highway speed. Leave ON unless testing."),
    dict(kind="bool", key="EnforceTorqueControl", title="Enforce Torque Lateral Control",
         desc="Force torque steering control. Not used while NNLC is on.", disabled_if="NeuralNetworkLateralControl"),
    dict(kind="bool", key="LiveTorqueParamsToggle", title="Torque Self-Tune", requires="EnforceTorqueControl",
         desc="Learn torque parameters live for cars that don't use torque control by default."),
    dict(kind="bool", key="LiveTorqueParamsRelaxedToggle", title="Self-Tune: Less Strict (Beta)", requires="LiveTorqueParamsToggle",
         desc="Lets the self-tune learner be more forgiving when accepting data."),
    dict(kind="bool", key="CustomTorqueParams", title="Custom Torque Tuning", requires="EnforceTorqueControl",
         desc="Override the offline torque values with the ones below."),
    dict(kind="bool", key="TorqueParamsOverrideEnabled", title="Manual Real-Time Tuning", requires="CustomTorqueParams",
         desc="Use the fixed values below instead of learned ones."),
    dict(kind="range", key="TorqueParamsOverrideLatAccelFactor", title="Lateral Accel Factor", requires="CustomTorqueParams",
         lo=1, hi=500, step=1, scale=True, desc="m/s^2 per unit torque."),
    dict(kind="range", key="TorqueParamsOverrideFriction", title="Friction", requires="CustomTorqueParams",
         lo=1, hi=100, step=1, scale=True, desc="Friction compensation."),
  ]),
  ("Lane Change & Blinker", [
    dict(kind="map", key="AutoLaneChangeTimer", title="Auto Lane Change by Blinker", vmap=ALC_TIMER, label=lambda v: ALC_LABELS.get(v, str(v)),
         desc="Off / Nudge (needs a wheel nudge) / Nudgeless / delay before an automatic lane change."),
    dict(kind="bool", key="AutoLaneChangeBsmDelay", title="Delay Lane Change with Blind Spot",
         desc="Wait while blind-spot monitoring sees a car in the target lane."),
    dict(kind="bool", key="BlinkerPauseLateralControl", title="Pause Steering with Blinker",
         desc="Pause lateral control while the blinker is on below the speed set below."),
    dict(kind="range", key="BlinkerMinLateralControlSpeed", title="Blinker Pause Below", requires="BlinkerPauseLateralControl",
         lo=0, hi=255, step=5, label=_mph, desc="Speed below which the blinker pauses steering."),
  ]),
  ("Cruise & Speed", [
    dict(kind="enum", key="LongitudinalPersonality", title="Driving Personality", onroad=True,
         buttons=["Aggressive", "Standard", "Relaxed"], desc="Following distance / acceleration style."),
    dict(kind="bool", key="ExperimentalMode", title="Experimental Mode", onroad=True,
         desc="End-to-end longitudinal: the model controls speed (slows for turns, stops at lights)."),
    dict(kind="bool", key="DynamicExperimentalControl", title="Dynamic Experimental Control (DEC)",
         desc="Let the model switch automatically between ACC and Experimental mode."),
    dict(kind="bool", key="SmartCruiseControlVision", title="Smart Cruise Control – Vision",
         desc="Slow down for curves ahead using the camera's predicted path."),
    dict(kind="bool", key="SmartCruiseControlMap", title="Smart Cruise Control – Map",
         desc="Slow down for curves ahead using offline OpenStreetMap data (downloaded in OSM panel)."),
    dict(kind="bool", key="CustomAccIncrementsEnabled", title="Custom ACC Speed Increments",
         desc="Custom set-speed step sizes for short/long button presses (sunnypilot longitudinal)."),
    dict(kind="range", key="CustomAccShortPressIncrement", title="ACC Short Press Step", requires="CustomAccIncrementsEnabled",
         lo=1, hi=10, step=1, label=_mph, desc=""),
    dict(kind="map", key="CustomAccLongPressIncrement", title="ACC Long Press Step", requires="CustomAccIncrementsEnabled",
         vmap=ACC_LONG, label=_mph, desc=""),
    dict(kind="bool", key="IntelligentCruiseButtonManagement", title="Intelligent Cruise Button Mgmt (Alpha)",
         desc="Emulate cruise button presses. Not available with openpilot longitudinal (on for this car)."),
    dict(kind="bool", key="DisengageOnAccelerator", title="Disengage on Accelerator",
         desc="Pressing the gas disengages sunnypilot."),
  ]),
  ("Speed Limit", [
    dict(kind="enum", key="SpeedLimitMode", title="Speed Limit Mode", buttons=["Off", "Info", "Warning", "Assist"],
         desc="Info: show limit. Warning: alert when over. Assist: adjust set speed to the limit."),
    dict(kind="enum", key="SpeedLimitPolicy", title="Speed Limit Source",
         buttons=["Car Only", "Map Only", "Car First", "Map First", "Combined"], desc="Where the speed limit comes from."),
    dict(kind="enum", key="SpeedLimitOffsetType", title="Speed Limit Offset Type", buttons=["None", "Fixed", "Percent"], desc=""),
    dict(kind="range", key="SpeedLimitValueOffset", title="Speed Limit Offset", lo=-30, hi=30, step=1, label=_speed_offset_label,
         desc="Added to the detected speed limit."),
  ]),
  ("Alerts & Display", [
    dict(kind="bool", key="GreenLightAlert", title="Green Light Alert (Beta)", onroad=True,
         desc="Chime when the light you're stopped at turns green and nobody is ahead."),
    dict(kind="bool", key="LeadDepartAlert", title="Lead Departure Alert (Beta)", onroad=True,
         desc="Chime when stopped and the car ahead starts moving."),
    dict(kind="enum", key="DevUIInfo", title="Developer UI", onroad=True, buttons=["Off", "Right", "Right+Bottom"],
         desc="Real-time metrics on the driving screen."),
    dict(kind="bool", key="IsMetric", title="Use Metric Units", onroad=True, desc="km/h instead of mph."),
    dict(kind="bool", key="IsLdwEnabled", title="Lane Departure Warnings", desc="Warn when drifting out of lane above 31 mph."),
    dict(kind="bool", key="AlwaysOnDM", title="Always-on Driver Monitoring", desc="Driver monitoring even when not engaged."),
  ]),
  ("Device & Recording", [
    dict(kind="map", key="MaxTimeOffroad", title="Max Time Offroad", onroad=True, vmap=OFFROAD_MIN, label=_offroad_minutes,
         desc="Shut down this long after the car turns off."),
    dict(kind="enum", key="DeviceBootMode", title="Wake-Up Behavior", onroad=True, buttons=["Standard", "Always Offroad"], desc=""),
    dict(kind="bool", key="QuietMode", title="Quiet Mode", onroad=True, desc="Mute non-critical sounds."),
    dict(kind="bool", key="OnroadUploads", title="Upload While Driving", onroad=True, desc="Allow uploads while onroad."),
    dict(kind="bool", key="RecordFront", title="Record Driver Camera", desc="Upload driver-camera data to help improve DM."),
    dict(kind="bool", key="RecordAudio", title="Record Audio", desc="Record microphone audio into the dashcam video."),
    dict(kind="bool", key="EnableCopyparty", title="copyparty File Server", onroad=True, desc="Browse/download routes and logs from a browser on the LAN."),
  ]),
]


class BackButton(Widget):
  """Same grey pill as the stock Network panel's Advanced/Back button."""
  def __init__(self):
    super().__init__()
    self._font = gui_app.font(FontWeight.MEDIUM)
    self.set_rect(rl.Rectangle(0, 0, 400, 100))

  def _render(self, _):
    color = rl.Color(74, 74, 74, 255) if self.is_pressed else rl.Color(57, 57, 57, 255)
    rl.draw_rectangle_rounded(self._rect, 0.6, 10, color)
    sz = measure_text_cached(self._font, "Back", 60)
    rl.draw_text_ex(self._font, "Back", rl.Vector2(self._rect.x + (self._rect.width - sz.x) / 2,
                                                   self._rect.y + (self._rect.height - sz.y) / 2), 60, 0, rl.WHITE)


class QuickSettingsLayout(Widget):
  """Matt Menu: a main list (one stock-style row per group, OPEN button) -> a page per group with a Back button."""
  def __init__(self):
    super().__init__()
    self._params = Params()
    self._rows: list[tuple[dict, ListItemSP]] = []
    self._pages: list[tuple[str, Scroller]] = []
    self._page: int | None = None
    self._title_font = gui_app.font(FontWeight.BOLD)
    self._back = BackButton()
    self._back.set_click_callback(self._close_page)

    main_items: list[Widget] = []
    for section, entries in CATALOG:
      rows = []
      for e in entries:
        if not self._key_ok(e):
          continue
        try:
          row = self._make_row(e)
        except Exception:
          continue  # never let one bad entry take down the UI
        rows.append(row)
        self._rows.append((e, row))
      if not rows:
        continue
      lock = ListItemSP(title="Driving settings are locked while onroad", title_color=LOCK_COLOR)
      lock.set_visible(lambda: not ui_state.is_offroad())
      idx = len(self._pages)
      self._pages.append((section, Scroller([lock, *rows], line_separator=True, spacing=0)))
      summary = ", ".join(e["title"] for e in entries[:4] if self._key_ok(e)) + (", ..." if len(rows) > 4 else "")
      row = button_item(section, "OPEN", summary, callback=lambda i=idx: self._open_page(i))   # stock row (draws icons)
      row.set_icon(SECTION_ICONS.get(section))
      main_items.append(row)
    self._main = Scroller(main_items, line_separator=True, spacing=0)

  def _open_page(self, idx):
    if not self._main.scroll_panel.is_touch_valid():
      return
    self._refresh()
    self._page = idx
    self._pages[idx][1].show_event()

  def _close_page(self):
    self._page = None

  # --- building ---
  def _key_ok(self, e) -> bool:
    if e["kind"] == "flag":
      return os.path.isdir(FLAG_DIR)
    try:
      self._params.check_key(e["key"])
      return True
    except Exception:
      return False

  def _enabled_fn(self, e):
    def fn():
      if not e.get("onroad", False) and not ui_state.is_offroad():
        return False
      req = e.get("requires")
      if req and not self._is_on(req):
        return False
      dis = e.get("disabled_if")
      if dis and self._is_on(dis):
        return False
      return True
    return fn

  def _is_on(self, key) -> bool:
    for e, _ in self._rows:
      if e["key"] == key and e["kind"] == "flag":
        return os.path.exists(os.path.join(FLAG_DIR, key))
    return self._params.get_bool(key)

  def _make_row(self, e) -> ListItemSP:
    k, en = e["kind"], self._enabled_fn(e)
    if k == "bool":
      row = toggle_item_sp(e["title"], e.get("desc"), param=e["key"], enabled=en)
    elif k == "flag":
      path = os.path.join(FLAG_DIR, e["key"])
      row = toggle_item_sp(e["title"], e.get("desc"), initial_state=os.path.exists(path), enabled=en,
                           callback=lambda state, p=path: self._set_flag(p, state))
    elif k == "enum":
      row = multiple_button_item_sp(e["title"], e.get("desc", ""), e["buttons"], param=e["key"],
                                    button_width=max(220, min(300, 1500 // len(e["buttons"]))))
      row.action_item.set_enabled(en)
    elif k == "map":
      row = option_item_sp(e["title"], e["key"], min(e["vmap"]), max(e["vmap"]), e.get("desc"), enabled=en,
                           value_map=e["vmap"], label_callback=e.get("label"))
    else:  # range
      row = option_item_sp(e["title"], e["key"], e["lo"], e["hi"], e.get("desc"), value_change_step=e.get("step", 1), enabled=en,
                           use_float_scaling=e.get("scale", False), label_callback=e.get("label"))
    return row

  @staticmethod
  def _set_flag(path, state):
    try:
      if state:
        open(path, "a").close()
      elif os.path.exists(path):
        os.remove(path)
    except OSError:
      pass

  # --- state sync (widgets only read their param once) ---
  def _refresh(self):
    for e, row in self._rows:
      a, k = row.action_item, e["kind"]
      try:
        if k == "bool":
          a.set_state(self._params.get_bool(e["key"]))
        elif k == "flag":
          a.set_state(os.path.exists(os.path.join(FLAG_DIR, e["key"])))
        elif k == "enum":
          a.selected_button = int(self._params.get(e["key"], return_default=True) or 0)
        elif k == "map":
          cur = self._params.get(e["key"], return_default=True)
          for idx, val in e["vmap"].items():
            if val == cur:
              a.current_value = idx
        else:
          cur = self._params.get(e["key"], return_default=True)
          a.current_value = int(round(float(cur) * 100)) if e.get("scale") else int(cur)
      except Exception:
        pass

  def _render(self, rect):
    if self._page is None:
      self._main.render(rect)
      return
    title, scroller = self._pages[self._page]
    self._back.set_position(rect.x, rect.y + 20)
    self._back.render()
    rl.draw_text_ex(self._title_font, title, rl.Vector2(rect.x + 450, rect.y + 35), 70, 0, rl.WHITE)
    scroller.render(rl.Rectangle(rect.x, rect.y + 140, rect.width, rect.height - 140))

  def show_event(self):
    self._page = None
    self._refresh()
    self._main.show_event()
