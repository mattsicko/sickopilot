"""
LOCAL PATCH (2026-12-03): sickopilot "Matt Menu" settings sections.

The settings sidebar is the Matt Menu; General / Steering / Cruise & Speed / Display & Alerts / Recording & Data are
SectionLayout pages built from the catalog below (stock rows; sub-pages open with an OPEN row and close with a Back pill) for the sunnypilot settings whose own panels are empty stubs on this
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
from openpilot.system.ui.widgets import Widget, DialogResult
from openpilot.system.ui.widgets.confirm_dialog import ConfirmDialog
from openpilot.system.ui.widgets.list_view import ToggleAction, button_item
from openpilot.system.ui.widgets.scroller_tici import Scroller

FLAG_DIR = os.getenv("SP_FLAG_DIR", "/data/panda_fw")   # env override = desktop preview

try:  # LOCAL PATCH (sickopilot): per-limit speed table (stored in FLAG_DIR/speed_table.json)
  from openpilot.sunnypilot.selfdrive.controls.lib import limit_speed as _ls
except Exception:
  _ls = None
from openpilot.system.ui.sunnypilot.widgets.option_control import OptionControlSP


class _TableSpeedControl(OptionControlSP):
  """+/- control for one row of the speed table (not a Params key)."""
  def __init__(self, limit, enabled):
    super().__init__("SpeedLimitValueOffset", limit, min(limit + 25, 90), 1, enabled,
                     label_callback=lambda v: f"{v} mph")
    self.limit = limit
    self.current_value = _ls.read_table()[limit]

  def set_value(self, value: int):
    if self.min_value <= value <= self.max_value:
      self.current_value = value
      try:
        _ls.write_entry(self.limit, value)
      except OSError:
        pass
LOCK_COLOR = rl.Color(255, 170, 60, 255)


def _mph(v): return f"{v} {'km/h' if ui_state.params.get_bool('IsMetric') else 'mph'}"


def _offroad_minutes(m):
  if m == 0:
    return "Always On"
  return f"{m // 60}h" if m >= 60 else f"{m}m"


def _speed_offset_label(v):
  t = int(ui_state.params.get("SpeedLimitOffsetType", return_default=True) or 0)
  return "-" if t == 0 else (f"{v}%" if t == 2 else f"{v:+d} " + ("km/h" if ui_state.params.get_bool("IsMetric") else "mph"))


ALC_TIMER = {0: -1, 1: 0, 2: 1, 3: 2, 4: 3, 5: 4, 6: 5}
ALC_LABELS = {-1: "Off", 0: "Nudge", 1: "Nudgeless", 2: "0.5 s", 3: "1 s", 4: "2 s", 5: "3 s"}
OFFROAD_MIN = {i: v for i, v in enumerate([0, 5, 10, 15, 30, 60, 120, 180, 300, 600, 1440, 1800])}
ACC_LONG = {1: 1, 2: 5, 3: 10}
ONROAD_TIMER = {0: 3, 1: 5, 2: 7, 3: 10, 4: 15, 5: 30, **{i: (i - 5) * 60 for i in range(6, 16)}}

# (section, [entries]); entry keys: kind, key, title, desc, onroad (allowed while driving), requires (param that must be on),
# restart (stock 'needs restart': requests an onroad cycle, locked while engaged), needs_long (only with openpilot longitudinal),
# confirm (Experimental Mode: stock first-time confirmation dialog)
CATALOG = [
  ("General", [
    dict(kind="bool", key="OpenpilotEnabledToggle", title="Enable sickopilot", restart=True,
         desc="Use sickopilot for adaptive cruise control and lane keep driver assistance. Your attention is required at all times."),
    dict(kind="bool", key="IsMetric", title="Use Metric Units", onroad=True, desc="km/h instead of mph."),
  ]),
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
    dict(kind="flag", key="lane_center", title="Lane Centering Assist", onroad=True,
         desc="Gently pulls the car back toward the middle of the lane on straight roads when it slowly drifts. "
              "Only with clear lane lines, never in curves, lane changes or with a blinker on; capped very low."),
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
    dict(kind="enum", key="LongitudinalPersonality", title="Driving Personality", onroad=True, needs_long=True,
         buttons=["Aggressive", "Standard", "Relaxed"], desc="Following distance / acceleration style."),
    dict(kind="flag", key="smooth_lead_off", invert=True, title="Matt's Smooth Braking Tune", onroad=True, needs_long=True,
         desc="When you catch up to a car or one cuts in, plan the gentlest way to your normal following distance: hold "
              "speed, then coast; brake gently only if coasting isn't enough. A faster car cutting in gets no braking. "
              "Very close, fast closing or a car braking hard ahead still get full stock braking. Off = stock behaviour."),
    dict(kind="bool", key="ExperimentalMode", title="Experimental Mode", onroad=True, needs_long=True, confirm=True,
         desc="End-to-end longitudinal: the model controls speed (slows for turns, stops at lights). Alpha quality; mistakes should be expected."),
    dict(kind="bool", key="DynamicExperimentalControl", title="Dynamic Experimental Control (DEC)",
         desc="Let the model switch automatically between ACC and Experimental mode."),
    dict(kind="bool", key="SmartCruiseControlVision", title="Smart Cruise Control – Vision",
         desc="Slow down for curves ahead using the camera's predicted path."),
    dict(kind="flag", key="smart_curve", title="Smart Curve Speed", onroad=True,
         requires="SmartCruiseControlVision",
         desc="One switch for all curve-speed improvements: knows bends ahead from the offline road map and from your own "
              "recorded drives (learned on the home server), slows early and gently, eases back up after, and on "
              "highways only slows when a curve needs more than this car's learned steering limit. Shows RECORDED ROAD "
              "/ MAP / CAMERA under the MAX box. Off = stock camera curve control."),
    dict(kind="flagenum", key="curve_firmness", title="Curve Cornering", onroad=True, requires="smart_curve", default=2,
         buttons=["Softest", "Soft", "Normal", "Firm", "Firmest"],
         desc="How hard Smart Curve Speed lets the car corner, i.e. how much it slows for curves. Normal = about 2.5 m/s^2 "
              "at 25 mph, 2.3 from 40 to 70 mph; each step is 10% gentler or firmer. Use Soft/Softest on wet or snowy roads. On roads only the map knows, "
              "it never plans firmer than Normal's 1.9 cap; the camera safety catches always stay on."),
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
         desc="Pressing the gas disengages sickopilot."),
  ]),
  ("Speed Limit", [
    dict(kind="flag", key="limit_speed", title="Drive at My Speed for Each Limit", onroad=True, needs_long=True,
         desc="When a speed limit is known (car's sign camera and/or map, see Speed Limit Source), cruise drives at the "
              "speed you choose below for that limit. Your MAX is still the ceiling, so set it high. No limit known = MAX "
              "as usual. Reacts as soon as the limit changes; slowing down for a lower limit is smooth. "
              "Best with Speed Limit Mode set to Info."),
    *[dict(kind="limittable", key="limit_speed", limit=lim, title=f"{lim} mph limit: drive at", onroad=True, requires="limit_speed",
           desc=f"Speed to drive when the posted limit is {lim} mph.") for lim in (_ls.LIMITS_MPH if _ls else ())],
    dict(kind="enum", key="SpeedLimitMode", title="Speed Limit Mode", buttons=["Off", "Info", "Warning", "Assist"],
         desc="Info: show limit. Warning: alert when over. Assist: adjust set speed to the limit."),
    dict(kind="enum", key="SpeedLimitPolicy", title="Speed Limit Source",
         buttons=["Car Only", "Map Only", "Car First", "Map First", "Combined"], desc="Where the speed limit comes from."),
    dict(kind="enum", key="SpeedLimitOffsetType", title="Speed Limit Offset Type", buttons=["None", "Fixed", "Percent"], desc=""),
    dict(kind="range", key="SpeedLimitValueOffset", title="Speed Limit Offset", lo=-30, hi=30, step=1, label=_speed_offset_label,
         desc="Added to the detected speed limit."),
  ]),
  ("Driving Screen", [
    dict(kind="bool", key="BlindSpot", title="Show Blind Spot Warnings", onroad=True,
         desc="Show a warning icon on the driving screen when the car's blind-spot monitor sees a vehicle beside you."),
    dict(kind="bool", key="ShowTurnSignals", title="Show Turn Signals", onroad=True,
         desc="Blinking turn-signal arrows at the top of the driving screen."),
    dict(kind="bool", key="StandstillTimer", title="Standstill Timer", onroad=True,
         desc="While stopped, show how long you've been stopped."),
    dict(kind="flag", key="road_name", title="Show Road Name", onroad=True,
         desc="Name of the road you're on, at the top of the screen. Needs OSM map data (Maps page)."),
    dict(kind="bool", key="HideVEgoUI", title="Hide Speedometer", onroad=True,
         desc="Don't draw the current speed on the driving screen."),
    dict(kind="flag", key="steering_arc", title="Steering Arc", onroad=True,
         desc="Arc at the bottom of the screen showing how hard sickopilot is steering."),
    dict(kind="flag", key="accel_bar", title="Gas / Brake Strip", onroad=True,
         desc="Strip on the left edge: green = accelerating (your foot or cruise), red = braking, blue = coasting."),
    dict(kind="flag", key="adjacent_speeds_off", invert=True, title="Adjacent Lane Speeds", onroad=True,
         desc="Small speed badges on the nearest car in the lane to your left and right (from the car's radar). "
              "Red when that car is slower than you."),
    dict(kind="enum", key="ChevronInfo", title="Lead Car Info", onroad=True, buttons=["Off", "Distance", "Speed", "Time", "All"],
         desc="Badge under the marker for the car ahead: its speed (default, true speed like the speedometer), distance, and/or time to reach it."),
    dict(kind="bool", key="RainbowMode", title="Rainbow Path", onroad=True, desc="Draw the predicted path as an animated rainbow."),
  ]),
  ("Screen & Brightness", [
    dict(kind="range", key="OnroadScreenOffBrightness", title="Onroad Brightness", onroad=True, lo=0, hi=22, step=1,
         label=lambda v: {0: "Auto", 1: "Auto (Dark)", 2: "Screen Off"}.get(v, f"{(v - 2) * 5}%"),
         desc="Screen brightness while driving after the delay below. Auto (Dark) lets auto brightness go dimmer. "
              "Alerts and tapping the screen bring it back."),
    dict(kind="map", key="OnroadScreenOffTimer", title="Dim After", onroad=True, vmap=ONROAD_TIMER,
         label=lambda v: f"{v} s" if v < 60 else f"{v // 60} min", desc="How long after the last tap or alert before dimming."),
    dict(kind="range", key="InteractivityTimeout", title="Settings Auto-Close", onroad=True, lo=0, hi=120, step=10,
         label=lambda v: "Default" if not v else (f"{v} s" if v < 60 else f"{v // 60} min" + (f" {v % 60} s" if v % 60 else "")),
         desc="Close settings and return to the driving/home screen after this long without a tap."),
  ]),
  ("Alerts & Display", [
    dict(kind="bool", key="GreenLightAlert", title="Green Light Alert (Beta)", onroad=True,
         desc="Chime when the light you're stopped at turns green and nobody is ahead."),
    dict(kind="bool", key="LeadDepartAlert", title="Lead Departure Alert (Beta)", onroad=True,
         desc="Chime when stopped and the car ahead starts moving."),
    dict(kind="enum", key="DevUIInfo", title="Developer UI", onroad=True, buttons=["Off", "Right", "Bottom", "Right+Bottom"],
         desc="Real-time metrics on the driving screen."),
    dict(kind="bool", key="IsLdwEnabled", title="Lane Departure Warnings", desc="Warn when drifting out of lane above 31 mph."),
    dict(kind="bool", key="AlwaysOnDM", title="Always-on Driver Monitoring", desc="Driver monitoring even when not engaged."),
  ]),
  ("Device & Recording", [
    dict(kind="map", key="MaxTimeOffroad", title="Max Time Offroad", onroad=True, vmap=OFFROAD_MIN, label=_offroad_minutes,
         desc="Shut down this long after the car turns off."),
    dict(kind="enum", key="DeviceBootMode", title="Wake-Up Behavior", onroad=True, buttons=["Standard", "Always Offroad"], desc=""),
    dict(kind="bool", key="QuietMode", title="Quiet Mode", onroad=True, desc="Mute non-critical sounds."),
    dict(kind="bool", key="OnroadUploads", title="Upload While Driving", onroad=True, desc="Allow uploads while onroad."),
    dict(kind="bool", key="RecordFront", title="Record Driver Camera", restart=True, desc="Upload driver-camera data to help improve DM."),
    dict(kind="bool", key="RecordAudio", title="Record Audio", restart=True, desc="Record microphone audio into the dashcam video."),
    dict(kind="bool", key="EnableCopyparty", title="copyparty File Server", onroad=True, desc="Browse/download routes and logs from a browser on the LAN."),
  ]),
]


def _group(name):
  return next(entries for title, entries in CATALOG if title == name)


def _pick(name, keys):
  return [e for e in _group(name) if e["key"] in keys]


_STEER = _group("Steering")
_TORQUE_KEYS = {"EnforceTorqueControl", "LiveTorqueParamsToggle", "LiveTorqueParamsRelaxedToggle", "CustomTorqueParams",
                "TorqueParamsOverrideEnabled", "TorqueParamsOverrideLatAccelFactor", "TorqueParamsOverrideFriction"}
_DEVICE = _group("Device & Recording")
_GENERAL_DEVICE = {"MaxTimeOffroad", "DeviceBootMode", "QuietMode"}

# section -> (entries on the page, [(sub-page title, entries | widget factory)])
SECTIONS = {
  "General": (_group("General") + [e for e in _DEVICE if e["key"] in _GENERAL_DEVICE], []),
  "Steering": ([e for e in _STEER if e["key"] not in _TORQUE_KEYS],
               [("Lane Change & Blinker", _group("Lane Change & Blinker")), ("Torque Tuning", [e for e in _STEER if e["key"] in _TORQUE_KEYS])]),
  "Cruise & Speed": (_group("Cruise & Speed"), [("Speed Limit", _group("Speed Limit"))]),
  "Display & Alerts": (_group("Driving Screen") + _group("Alerts & Display"), [("Screen & Brightness", _group("Screen & Brightness"))]),
  "Recording & Data": ([e for e in _DEVICE if e["key"] not in _GENERAL_DEVICE], [("Firehose", "firehose")]),
}
ALL_ENTRIES = [e for _, entries in CATALOG for e in entries]


def _widget_factory(name):
  if name == "firehose":
    from openpilot.selfdrive.ui.layouts.settings.firehose import FirehoseLayout
    return FirehoseLayout()
  raise KeyError(name)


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


class SectionLayout(Widget):
  """One Matt Menu section (a settings sidebar entry)."""
  def __init__(self, section: str):
    super().__init__()
    self._params = Params()
    self._rows: list[tuple[dict, ListItemSP]] = []
    self._subs: list[tuple[str, Widget]] = []
    self._sub: int | None = None
    self._title_font = gui_app.font(FontWeight.BOLD)
    self._back = BackButton()
    self._back.set_click_callback(self.close_subpage)

    entries, subs = SECTIONS[section]
    items: list[Widget] = [self._lock_note(), *self._build_rows(entries)]
    for title, spec in subs:
      try:
        page = _widget_factory(spec) if isinstance(spec, str) else Scroller([self._lock_note(), *self._build_rows(spec)], line_separator=True, spacing=0)
      except Exception:
        continue
      idx = len(self._subs)
      self._subs.append((title, page))
      summary = ", ".join(e["title"] for e in spec[:4]) + (", ..." if len(spec) > 4 else "") if not isinstance(spec, str) else ""
      items.append(button_item(title, "OPEN", summary or None, callback=lambda i=idx: self._open_subpage(i)))
    self._main = Scroller(items, line_separator=True, spacing=0)

  # --- building ---
  @staticmethod
  def _lock_note():
    note = ListItemSP(title="Driving settings are locked while onroad", title_color=LOCK_COLOR)
    note.set_visible(lambda: not ui_state.is_offroad())
    return note

  def _build_rows(self, entries):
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
    return rows

  def _key_ok(self, e) -> bool:
    if e["kind"] in ("flag", "flagenum", "limittable"):
      return os.path.isdir(FLAG_DIR) and (e["kind"] != "limittable" or _ls is not None)
    try:
      self._params.check_key(e["key"])
      return True
    except Exception:
      return False

  def _enabled_fn(self, e):
    def fn():
      if not e.get("onroad", False) and not ui_state.is_offroad():
        return False
      if e.get("restart") and ui_state.engaged:
        return False
      if e.get("needs_long") and ui_state.CP is not None and not ui_state.has_longitudinal_control:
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
    if any(e["key"] == key and e["kind"] == "flag" for e in ALL_ENTRIES):
      return os.path.exists(os.path.join(FLAG_DIR, key))
    return self._params.get_bool(key)

  def _make_row(self, e) -> ListItemSP:
    k, en = e["kind"], self._enabled_fn(e)
    if k == "bool" and e.get("confirm"):
      row = toggle_item_sp(e["title"], e.get("desc"), initial_state=self._params.get_bool(e["key"]), enabled=en,
                           callback=lambda state, e=e: self._confirm_toggle(e, state))
    elif k == "bool":
      cb = (lambda state: self._params.put_bool("OnroadCycleRequested", True)) if e.get("restart") else None
      row = toggle_item_sp(e["title"], e.get("desc"), param=e["key"], enabled=en, callback=cb)
    elif k == "flag":
      path = os.path.join(FLAG_DIR, e["key"])
      inv = e.get("invert", False)  # invert: file present = feature OFF (default on)
      row = toggle_item_sp(e["title"], e.get("desc"), initial_state=os.path.exists(path) != inv, enabled=en,
                           callback=lambda state, p=path, inv=inv: self._set_flag(p, state != inv))
    elif k == "flagenum":   # choice saved as a number in a small file in FLAG_DIR (no Params key needed)
      row = multiple_button_item_sp(e["title"], e.get("desc", ""), e["buttons"], selected_index=self._flagenum_get(e),
                                    button_width=max(220, min(300, 1500 // len(e["buttons"]))),
                                    callback=lambda i, e=e: self._flagenum_set(e, i))
      row.action_item.set_enabled(en)
    elif k == "limittable":
      row = ListItemSP(title=e["title"], description=e.get("desc"), action_item=_TableSpeedControl(e["limit"], en))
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

  def _confirm_toggle(self, e, state):
    """Stock Experimental Mode behaviour: confirm the first time it is turned on."""
    if state and not self._params.get_bool(e["key"] + "Confirmed"):
      def done(result):
        if result == DialogResult.CONFIRM:
          self._params.put_bool(e["key"], True)
          self._params.put_bool(e["key"] + "Confirmed", True)
        else:
          self._refresh()
      gui_app.set_modal_overlay(ConfirmDialog(f"<h1>{e['title']}</h1><br><p>{e.get('desc', '')}</p>", "Enable", rich=True), callback=done)
    else:
      self._params.put_bool(e["key"], state)

  @staticmethod
  def _flagenum_get(e) -> int:
    try:
      with open(os.path.join(FLAG_DIR, e["key"])) as f:
        i = int(f.read().strip())
      return i if 0 <= i < len(e["buttons"]) else e.get("default", 0)
    except (OSError, ValueError):
      return e.get("default", 0)

  @staticmethod
  def _flagenum_set(e, i):
    try:
      p = os.path.join(FLAG_DIR, e["key"])
      with open(p + ".tmp", "w") as f:
        f.write(str(int(i)))
      os.replace(p + ".tmp", p)
    except OSError:
      pass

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
          a.set_state(os.path.exists(os.path.join(FLAG_DIR, e["key"])) != e.get("invert", False))
        elif k == "flagenum":
          a.selected_button = self._flagenum_get(e)
        elif k == "limittable":
          a.current_value = _ls.read_table()[e["limit"]]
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

  # --- sub-pages ---
  def _open_subpage(self, idx):
    if not self._main.scroll_panel.is_touch_valid():
      return
    self.open_subpage(idx)

  def open_subpage(self, idx_or_title):
    idx = idx_or_title if isinstance(idx_or_title, int) else next((i for i, (t, _) in enumerate(self._subs) if t == idx_or_title), None)
    if idx is None:
      return
    self._refresh()
    self._sub = idx
    self._subs[idx][1].show_event()

  def close_subpage(self):
    if self._sub is not None:
      self._subs[self._sub][1].hide_event()
    self._sub = None
    self._refresh()

  def _render(self, rect):
    if self._sub is None:
      self._main.render(rect)
      return
    title, page = self._subs[self._sub]
    self._back.set_position(rect.x, rect.y + 20)
    self._back.render()
    rl.draw_text_ex(self._title_font, title, rl.Vector2(rect.x + 450, rect.y + 35), 70, 0, rl.WHITE)
    page.render(rl.Rectangle(rect.x, rect.y + 140, rect.width, rect.height - 140))

  def show_event(self):
    self._sub = None
    self._refresh()
    self._main.show_event()

  def hide_event(self):
    if self._sub is not None:
      self._subs[self._sub][1].hide_event()


# kept so older imports keep working
QuickSettingsLayout = lambda: SectionLayout("General")  # noqa: E731
