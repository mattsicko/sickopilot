#!/usr/bin/env python3
"""
Desktop preview of the comma 3 UI (raylib, 2160x1080) — renders a screen and saves a PNG.
  ui_preview.py list                        list panel names
  ui_preview.py home|onroad|nav [--show]    home screen / driving screen / driving + navigation map
  ui_preview.py "<sidebar section>" [--expand <sub-page>] [--scroll PX] [--show]
  extras: --set KEY=VAL[,KEY=VAL] (params)  --flags a,b (flag files, others cleared)  --demo (blinker, blind spot,
          road name, braking)  --stopped (car at standstill)  --search (tap the magnifier button)  --flagged (flag button just tapped)
--show opens a visible window you can click (close it to exit) instead of saving a screenshot.
Output: tools/local/preview/<name>.png
"""
import math, os, sys, time, tempfile
os.environ.setdefault("BIG", "1"); os.environ.setdefault("SCALE", "1")
os.environ.setdefault("OPENPILOT_PREFIX", "uipreview")
os.makedirs("/dev/shm/msgq_" + os.environ["OPENPILOT_PREFIX"], exist_ok=True)
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
os.environ.setdefault("NAV_ROADS_DB", os.path.expanduser("~/src/sp-fork-data/roads.sqlite"))
flag = os.path.join(tempfile.gettempdir(), "nav_map_enabled"); open(flag, "w").close()
os.environ.setdefault("NAV_MAP_FLAG", flag)
os.environ.setdefault("SP_FLAG_DIR", tempfile.gettempdir())

args = [a for a in sys.argv[1:] if not a.startswith("--")]
SHOW = "--show" in sys.argv
def _opt(name, default=None):
  if name in sys.argv:
    v = sys.argv[sys.argv.index(name) + 1]; args.remove(v); return v
  return default
SCROLL = int(_opt("--scroll", 0))
EXPAND = _opt("--expand")   # Matt Menu section: sub-page title
SETS = _opt("--set", "")
FLAGS = [f for f in _opt("--flags", "").split(",") if f]
DEMO, STOPPED = "--demo" in sys.argv, "--stopped" in sys.argv
for f in ("road_name", "steering_arc", "accel_bar", "smart_curve", "lane_center", "limit_speed"):
  fp = os.path.join(os.environ["SP_FLAG_DIR"], f)
  if f in FLAGS: open(fp, "w").close()
  elif os.path.exists(fp): os.remove(fp)
target = args[0] if args else "home"

import pyray as rl
import cereal.messaging as messaging
from cereal import log
from openpilot.common.params import Params
from openpilot.system.version import terms_version, training_version

p = Params()
p.put("HasAcceptedTerms", terms_version); p.put("CompletedTrainingVersion", training_version)
p.put("DongleId", "0000000000000000"); p.put_bool("IsMetric", False)
p.put("UpdaterCurrentDescription", "2025.003.000 / sickopilot / c1203fa / Dec 03")
for k in ("BlindSpot", "ShowTurnSignals", "StandstillTimer", "HideVEgoUI", "RainbowMode", "ChevronInfo", "OnroadScreenOffBrightness"):
  p.remove(k)
for kv in [x for x in SETS.split(",") if x]:
  k, v = kv.split("=")
  try:
    p.put_bool(k, v == "1") if v in ("0", "1") and k not in ("ChevronInfo", "DevUIInfo") else p.put(k, int(v))
  except Exception:
    p.put(k, int(v))

from openpilot.system.ui.lib.application import gui_app
if not SHOW:
  rl.set_config_flags(rl.ConfigFlags.FLAG_WINDOW_HIDDEN)
from openpilot.selfdrive.ui.layouts.main import MainLayout, MainState
from openpilot.selfdrive.ui.ui_state import ui_state

pm = messaging.PubMaster(["deviceState", "pandaStates", "driverStateV2", "carState", "gpsLocationExternal",
                          "navInstruction", "navRoute", "selfdriveState", "liveMapDataSP", "carControl", "longitudinalPlanSP"])
PEDAL_ACCEL = {"gas": 0.6, "brake": -1.2, "coast": -0.2}.get(os.getenv("PREVIEW_PEDAL", "brake"), -1.2)

# fake route: north on Westminster St area, Providence RI -> turn right in 0.2 mi
ROUTE = [(41.8230, -71.4130), (41.8240, -71.4120), (41.8247, -71.4105), (41.8255, -71.4090), (41.8262, -71.4075),
         (41.8268, -71.4060), (41.8280, -71.4060), (41.8295, -71.4058)]
def bearing(a, b):
  y = math.sin(math.radians(b[1]-a[1])) * math.cos(math.radians(b[0]))
  x = math.cos(math.radians(a[0]))*math.sin(math.radians(b[0])) - math.sin(math.radians(a[0]))*math.cos(math.radians(b[0]))*math.cos(math.radians(b[1]-a[1]))
  return (math.degrees(math.atan2(y, x)) + 360) % 360

def publish(onroad, nav):
  ds = messaging.new_message("deviceState"); ds.deviceState.started = onroad
  ds.deviceState.networkType = log.DeviceState.NetworkType.wifi; pm.send("deviceState", ds)
  ps = messaging.new_message("pandaStates", 1); ps.pandaStates[0].pandaType = log.PandaState.PandaType.dos
  ps.pandaStates[0].ignitionLine = onroad; pm.send("pandaStates", ps)
  d = messaging.new_message("driverStateV2"); d.driverStateV2.leftDriverData.faceOrientation = [0, 0, 0]; pm.send("driverStateV2", d)
  cs = messaging.new_message("carState", valid=True); c_ = cs.carState
  c_.vEgo = 0.0 if (STOPPED or not onroad) else 13.4; c_.standstill = STOPPED
  if DEMO:
    c_.leftBlinker = True; c_.rightBlindspot = True; c_.aEgo = -1.5
    if os.getenv("PREVIEW_DANGER"):   # signalling toward the occupied blind spot
      c_.leftBlinker = False; c_.rightBlinker = True
  pm.send("carState", cs)
  if DEMO and os.getenv("PREVIEW_LIMIT_MPH", "45") != "0":
    lp = messaging.new_message("longitudinalPlanSP", valid=True); r = lp.longitudinalPlanSP.speedLimit.resolver
    r.speedLimit = float(os.getenv("PREVIEW_LIMIT_MPH", "45")) * 0.44704; r.speedLimitValid = True; pm.send("longitudinalPlanSP", lp)
  if DEMO:
    cc = messaging.new_message("carControl", valid=True); cc.carControl.longActive = True
    cc.carControl.actuators.accel = PEDAL_ACCEL; pm.send("carControl", cc)
  if DEMO:
    lm = messaging.new_message("liveMapDataSP", valid=True); lm.liveMapDataSP.roadName = os.getenv("PREVIEW_ROAD", "Westminster Street"); pm.send("liveMapDataSP", lm)
  if nav:
    g = messaging.new_message("gpsLocationExternal", valid=True); gl = g.gpsLocationExternal
    gl.hasFix = True; gl.latitude, gl.longitude = ROUTE[2]; gl.speed = 13.4; gl.bearingDeg = bearing(ROUTE[2], ROUTE[3])
    gl.unixTimestampMillis = int(time.time() * 1000); pm.send("gpsLocationExternal", g)
    ni = messaging.new_message("navInstruction", valid=True); n = ni.navInstruction
    n.maneuverPrimaryText = "Dorrance Street"; n.maneuverDistance = 320; n.maneuverType = "turn"; n.maneuverModifier = "right"
    n.distanceRemaining = 2110; n.timeRemaining = 240; pm.send("navInstruction", ni)
    nr = messaging.new_message("navRoute", valid=True); c = nr.navRoute.init("coordinates", len(ROUTE))
    for i, (la, lo) in enumerate(ROUTE): c[i].latitude, c[i].longitude = la, lo
    pm.send("navRoute", nr)

gui_app.init_window("UI")
main = MainLayout(); main.set_rect(rl.Rectangle(0, 0, gui_app.width, gui_app.height))
onroad, nav = target in ("onroad", "nav"), target == "nav"
settings = main._layouts[MainState.SETTINGS]
if target == "list":
  print("\n".join(str(i.name) for i in settings._panels.values())); sys.exit(0)
if target not in ("home", "onroad", "nav"):
  match = [k for k, i in settings._panels.items() if str(i.name).lower() == target.lower()]
  if not match:
    sys.exit(f"unknown panel {target!r}; try: list")
  main.open_settings(match[0])

out_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "preview"); os.makedirs(out_dir, exist_ok=True)
out = os.path.join(out_dir, target.replace(" ", "_").lower() + (f"_{EXPAND.replace(' ', '_').lower()}" if EXPAND else "") + (f"_s{SCROLL}" if SCROLL else "") + ".png")
t0, frames, scrolled = time.monotonic(), 0, False
for should_render in gui_app.render():
  if frames % 3 == 0:
    publish(onroad, nav)
  ui_state.update()
  if should_render:
    main.render()
  frames += 1
  if frames == 12 and "--flagged" in sys.argv:   # flag button just tapped (2nd flag of the drive)
    _fb = getattr(main._layouts[MainState.ONROAD]._hud_renderer, "_flag", None)
    if _fb is not None:
      _fb.count, _fb._flash_until = 2, time.monotonic() + 60
  if frames == 12 and "--search" in sys.argv:   # simulate a tap on the magnifier button
    from openpilot.selfdrive.ui.sunnypilot import nav_search
    nav_search.request()
  if not scrolled and frames == 10 and target not in ("home", "onroad", "nav"):
    panel = settings._panels[settings._current_panel].instance
    if EXPAND and hasattr(panel, "open_subpage"):   # Matt Menu section: open a sub-page
      panel.open_subpage(next((t for t, _ in panel._subs if t.lower() == EXPAND.lower()), EXPAND))
    sc = getattr(panel, "_scroller", None) or getattr(panel, "_main", None)
    if SCROLL and sc is not None:
      sc.scroll_panel.set_offset(-SCROLL)
    scrolled = True
  if not SHOW and time.monotonic() - t0 > float(os.getenv("PREVIEW_SECS", "3.0")):
    rl.rl_draw_render_batch_active()  # flush queued draws before reading pixels
    img = rl.load_image_from_screen(); rl.export_image(img, out); rl.unload_image(img)
    print(out); break
