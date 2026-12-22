"""
LOCAL PATCH (sickopilot, 2026-12-04): curve speed below highway speed from the offline road lines + camera fine-tune.

Why: on back roads the camera only sees a bend's real sharpness 1-2 s ahead, so stock SCC-Vision brakes hard and late
and overshoots low. The road lines (/data/nav/roads.sqlite) show every bend 8+ s ahead; drive logs showed the map is
almost never gentler than the real bend (except turns at junctions) but often sharper (roughly drawn roads).

So for every point of the road ahead the map gives a RANGE of possible sharpness:
  sharp end  = map curvature (tight 20 m smoothing, max with 50 m) * SHARP_MARGIN
  gentle end = map curvature / GENTLE_RATIO        (real bends were up to ~1.9x gentler than the map)
and the car eases toward a target speed in the middle of the matching speed range, but never more than DV_FIX above
the sharp-end speed (what can still be shed gently once the camera sees the bend). Close in (< NEAR_T s) the camera's
measurement decides within the range: gentler -> keep speed / ease back up, sharper -> brake a little more.
Braking builds gradually (jerk limited) and acceleration out of the curve ramps up.

Falls back to stock SCC-Vision (+SCC-Map) whenever: no road match, poor GPS, the path ahead ends at a junction within
the look-ahead (it doesn't know which way you'll go), or the camera clearly sees a curve the map doesn't.
Enabled by FLAG_DIR/smart_curve (Matt Menu > Cruise > Smart Curve Speed). On highways it runs alongside curve_learned
(lower target wins).
"""
import math
import os
import threading
import time

import numpy as np

from openpilot.selfdrive.car.cruise import V_CRUISE_UNSET

FLAG_DIR = os.getenv("SP_FLAG_DIR", "/data/panda_fw")
FLAG = os.path.join(FLAG_DIR, "smart_curve")
      # one toggle: Smart Curve Speed (also curve_learned)

MPH = 0.44704
V_MIN, V_MAX = 15 * MPH, 90 * MPH        # operating range (on highways combined with curve_learned: lower wins)
# cornering force target by speed at the tightest point of the curve: a simple hand-set comfort rule (firmer at low
# speed, gentler at high speed), scaled by the "Curve Cornering" setting (FLAG_DIR/curve_firmness = 0..4).
# One table for every road; the curve speed is solved so v^2 * k = A_LAT(v).
A_LAT_MPH = np.array([15.0, 25.0, 40.0, 55.0, 70.0, 80.0])
A_LAT_BASE = np.array([2.7, 2.5, 2.3, 2.3, 2.3, 2.2])   # 55-70 mph: 2.3 = what the logs show the car tracks well (60-80% torque)
FIRMNESS_FILE = os.path.join(FLAG_DIR, "curve_firmness")
FIRMNESS_SCALE = (0.80, 0.90, 1.00, 1.10, 1.20)      # Softest, Soft, Normal, Firm, Firmest
A_LAT = A_LAT_BASE * float(os.getenv("MC_A_SCALE", "1.0"))


def read_firmness():
  """setting index 0..4 (2 = Normal if missing/bad)."""
  try:
    with open(FIRMNESS_FILE) as f:
      i = int(f.read().strip())
    return i if 0 <= i < len(FIRMNESS_SCALE) else 2
  except (OSError, ValueError):
    return 2


def set_firmness(i):
  global A_LAT
  A_LAT = A_LAT_BASE * FIRMNESS_SCALE[i] * float(os.getenv("MC_A_SCALE", "1.0"))


# LOCAL PATCH (2026-12-04 evening, drives b6/b9 flags): steering ceiling under every Curve Cornering setting. Measured on
# 19 drives (a7-b9), engaged: the RAV4 tracks the requested lateral accel cleanly up to ~2.2 m/s^2 at 25-40 mph (8% of
# samples at full torque; 2.4 -> 23%, 2.8 -> 62%) and ~2.4-2.5 at 40-55 mph (2.4 -> 5%, 2.8 -> 38%). Firmest (x1.2)
# planned 2.8-3.0 there; the car then braked mid-turn when the camera check (2.1) saw the bend.
A_CEIL_MPH = np.array([25.0, 40.0, 55.0])
A_CEIL = np.array([float(x) for x in os.getenv("MC_A_CEIL", "2.2,2.3,2.5").split(",")])


def a_lat_at(v):
  vm = np.asarray(v) / MPH
  return np.minimum(np.interp(vm, A_LAT_MPH, A_LAT), np.interp(vm, A_CEIL_MPH, A_CEIL))


def curve_speed(k, extra=0.0, cap=np.inf):
  """speed whose own cornering target (capped, +extra) is reached on curvature k (fixed point of v = sqrt(A(v)/k)).
  cap: MAP_ONLY_CAP where the sharpness is only the map's guess (can be 1.5x off), inf on recorded road."""
  k = np.maximum(np.asarray(k, dtype=float), 1e-5)
  v = np.sqrt(2.3 / k)
  for _ in range(4):
    v = np.sqrt((np.minimum(a_lat_at(v), cap) + extra) / k)
  return v


# camera catches capped at the map-only limit even on recorded road. OFF since 2026-12-04 evening: with the steering
# ceiling the plan never exceeds what the car can steer, and a capped camera (2.1) below the plan (up to 2.5) braked
# mid-turn on bends the memory had right (b9 flags 2/6/7). Recorded road: camera allows the plan + (A_CAM - A_MAP).
CAM_CAP_ALWAYS = os.getenv("MC_CAM_CAP_ALWAYS", "0") == "1"
MAP_ONLY_CAP = float(os.getenv("MC_MAP_ONLY_CAP", "1.9"))   # map-only stretches: never plan firmer than this
A_MAP = 1.9                               # m/s^2 lateral target for planned curve speeds
A_CAM = 2.1                               # m/s^2 limit applied to what the camera measures close in
A_NOW = 2.3                               # m/s^2 hard limit on the curvature being driven right now
SHARP_MARGIN = 1.05
HWY_SMOOTH_M = float(os.getenv("MC_HWY_SMOOTH_M", "120"))   # curvature smoothing on motorway/trunk lines
GENTLE_RATIO = 1.9
DV_FIX = 1.0                              # m/s (~2 mph) max late correction we plan to leave for the camera
NEAR_T = 1.5                              # s: camera curvature is trusted this close
PLAN_DECEL = 0.8                          # m/s^2 nominal braking profile toward a curve
REACT_T = float(os.getenv("MC_REACT_T", "0.8"))          # 2026-12-14 (was 0.5): Matt finishes slowing 0.5-1.2 s before the tightest point (1362 manual turns)
A_MIN, A_OUT = -2.5, float(os.getenv("MC_A_OUT", "0.5"))   # 0.6 -> 0.5 2026-12-20 (Matt: no downshift + surge out of turns);  # 0.8 tried 2026-12-14: same-curve sims vs 233 Matt turns gave +0.79 vs his +0.39 (p75 +0.61)
JERK_IN, JERK_IN_URGENT, JERK_OUT = 0.6, 1.5, 0.8   # JERK_OUT 0.5 -> 0.8: back on the gas ~1 s after the apex like Matt
# recorded road: camera within this x the measured bend -> 1.5-4 s camera net uses the camera/memory average (2026-12-04).
# 1.5 (ON since the pass-count gate below): Best Road turn-in braking -1.56 -> -1.16. Without the gate, test drive b0
# curve 14 went 2.66 -> 2.93 lateral where a one-drive memory under-read a short sharp bend. 0 = off.
CAM_MEM_TRUST = float(os.getenv("MC_CAM_MEM_TRUST", "1.5"))
# ...and only where the memory comes from at least this many separate drives: a bend learned from ONE drive can be
# 30-50% off on short sharp bends (b0 @902 m / @8633 m: one pass each, driven R85/R56 vs memory R126/R74), while
# bends with 3+ passes agree within ~5% (Best Road: R160/161/163, R112/118/123, R184/185/188).
# Passes = separate drives within ~5-7 m (bendmem_build.py from 2026-12-04; older memories count per cell = fewer).
CAM_MEM_MIN_PASSES = float(os.getenv("MC_CAM_MEM_MIN_PASSES", "3"))
# LOCAL PATCH (2026-12-14, Matt: "turns already recorded from a previous drive ... no longer need to wait to drive a
# curve three times"): ONE clean drive (GPS < 3 m, >= 27 mph; bendmem_core CLEAN_*) also makes a bend well-measured -
# single clean readings are within -15..+16% (80%) of the multi-drive consensus. Bends with fewer than
# CAM_MEM_MIN_PASSES drives keep a tighter camera check: the camera decides once it sees CAM_MEM_TRUST_FEW x the bend.
ONE_CLEAN = os.getenv("MC_ONE_CLEAN", "1") == "1"
CAM_MEM_TRUST_FEW = float(os.getenv("MC_CAM_MEM_TRUST_FEW", "1.25"))
# LOCAL PATCH (2026-12-14, Matt: "the map is a general guideline ... as we approach the curve and it becomes visible to
# the camera, update the planned speed live, smoothly"): on map-only bends the camera's (time-scaled) reading is blended
# into the plan from CAM_BLEND_T s out, its share growing to all of it at MAP_CAM_T (was: map alone until MAP_CAM_T,
# then the camera at once). The change in plan arrives gradually and earlier, so it needs gentler braking. 0 = off.
CAM_BLEND_T = float(os.getenv("MC_CAM_BLEND_T", "4.0"))
# ...but only to LOWER the plan: the far camera reads bends gentler than they are (median 0.93 at 3 s), and letting it
# raise the plan made the car enter faster and then brake in the bend (county sims: in-bend braking < -1.2 89 -> 102).
# Sharper than the map: slow sooner and gentler; gentler than the map: wait for the close-in reading (MAP_CAM_T).
CAM_BLEND_DOWN = os.getenv("MC_CAM_BLEND_DOWN", "1") == "1"
STAY_DECEL = 0.05                         # m/s^2: keep braking only while at least this much is still needed (2026-12-04)
BRAKE_HORIZON_T = 8.0                     # s: bends farther than this + a PLAN_DECEL stop never ask for braking (2026-12-04)
START_DECEL = float(os.getenv("MC_START_DECEL", "0.55"))                        # m/s^2 needed before we start acting (0.6 -> 0.4 2026-12-15 -> 0.55 2026-12-22: 0.4 crawled 8 s+)
# camera mid range (NEAR_T..MID_T s): it sees bends gentler the further out they are, so scale it up (as curve_learned)
MID_T = 4.0
ANTICIPATE_T = [0.0, 2.0, 4.0]
ANTICIPATE_K = [1.0, 1.1, 1.25]
CAM_PERSIST = 3                           # frames: ignore one-frame blips
# bend memory (your own recorded drives): where the road ahead was driven before, its real sharpness replaces the
# map's guess; the range shrinks to a small margin for GPS/lane differences
MEM_SHARP = float(os.getenv("MC_MEM_SHARP", "1.10"))
MEM_GENTLE = 1.05
MID_MEM_NOBOOST = os.getenv("MC_MID_MEM_NOBOOST", "1") == "1"   # recorded bend: camera net unboosted, plan limits (2026-12-05)
MEM_PLAN_SHARP = os.getenv("MC_MEM_PLAN_SHARP", "1") == "1"     # recorded road: plan for the sharp speed (2026-12-05)
# LOCAL PATCH (2026-12-14, Matt: "slows much more than the planned turn speed, as I've already started the turn"):
# on bends measured on CAM_MEM_MIN_PASSES+ drives, the camera's last-1.5 s reading may lower the bend's planned speed by
# at most MEM_NEAR_FLOOR unless it sees clearly more bend than recorded (> CAM_MEM_TRUST x) - drive de West Sand Lake:
# 42.8 -> 37.5 mph target cut at turn-in on a 3-drive bend (camera reads ~6% sharp at 1 s on average, more on some).
# LOCAL PATCH (2026-12-14, Matt: "brake gradually into the turn, but not from a super long distance; coast into the
# turn to drop some speed whenever possible"): once a bend ahead needs >= COAST_START m/s^2 of slowing and is within
# COAST_T_MAX s, lift off (the car's own coasting decel, a_coast from the planner incl. slope) - gentle brakes only
# for whatever coasting can't do; firmer needs still start braking at START_DECEL, jerk limited, as before.
COAST_START = float(os.getenv("MC_COAST_START", "0.45"))  # 0.30 -> 0.45 2026-12-22 (with START_DECEL 0.4 -> 0.55)
# LOCAL PATCH (2026-12-22, Matt: "still slowing down much earlier than it needs to"): drives 109-113 eased off at
# 0.2-0.4 m/s^2 for 8-18 s before bends. Where the bend that asks for the slowing is RECORDED (measured, no late
# camera correction) start later and firmer; map-only bends keep a gentler start (the camera often finds them
# sharper than the map, and a late start leaves that correction inside the bend).
START_DECEL_REC = float(os.getenv("MC_START_DECEL_REC", "-1"))   # < 0: same as START_DECEL. 0.7 -> off 2026-12-22: on drive 110 S-bends the late start left stock vision braking -1.6 in the bend
COAST_START_REC = float(os.getenv("MC_COAST_START_REC", "-1"))   # < 0: same as COAST_START
COAST_T_MAX = float(os.getenv("MC_COAST_T_MAX", "6.0"))   # Matt: 10 s before the turn is excessive
A_COAST_DEFAULT = -0.35
MEM_NEAR_FLOOR = float(os.getenv("MC_MEM_NEAR_FLOOR", "0.95"))
MEM_WITH_STOCK_MARGIN = 0.5               # recorded road: stock joins only if the camera sees clearly more than recorded
SOURCE_FILE = os.getenv("SP_ROAD_SOURCE_FILE", "/dev/shm/sp_road_source")   # read by the driving-screen indicator
SOURCE_HOLD_S = 1.0
TURN_FILE = os.getenv("SP_TURN_SPEED_FILE", "/dev/shm/sp_turn_speed")        # planned speed for the turn ahead (m/s)
TURN_LOOK_T, TURN_LOOK_MIN = 8.0, 120.0   # s / m ahead the driving-screen turn speed covers
WITH_STOCK_MARGIN = -0.3                  # m/s^2: camera predicts this much more lateral accel than the map -> stock too
EXIT_DECEL = float(os.getenv("MC_EXIT_DECEL", "0.6"))                          # m/s^2: don't speed up more than could be gently shed before the next bend (0.4 -> 0.25 2026-12-15 -> 0.6 2026-12-20: 0.25 held the speed down on straights)
# LOCAL PATCH (2026-12-06, drive be flag 1, West Sand Lake Rd R190, 10-drive memory): below START_DECEL the controller
# said "clear road" and put no cap on speeding up, so speed-limit assist accelerated (+0.7, 44 -> 50 mph) into a known
# bend and the car then braked -2.1 inside it. Now, on the open road too, never accelerate past what could be shed at
# EXIT_DECEL before each bend ahead (the rule already used when exiting a bend). MC_HOLD_FOR_BEND=0 turns it off.
# Replay of the real inputs showed the shed-at-EXIT_DECEL ceiling alone still allows ~49 mph until 8 s out (braking
# only starts once START_DECEL is needed, the Toyota takes ~1 s to go from gas to real braking, and the camera reads
# the bend tighter close in), so the hold plans to be AT the bend's speed HOLD_NEAR_T seconds before reaching it.
HOLD_FOR_BEND = os.getenv("MC_HOLD_FOR_BEND", "1") == "1"
HOLD_MARGIN = 0.3                         # m/s: only hold when the bend limit is clearly below the set speed
HOLD_NEAR_T = float(os.getenv("MC_HOLD_NEAR_T", "3.0"))   # s
# the hold only stops speeding up (floor HOLD_MIN_A): letting it also slow the car made sharp intersection-type turns
# 10-15 mph slower in the regression sims (crawling 3 s before the turn); slowing stays with the braking logic
HOLD_MIN_A = float(os.getenv("MC_HOLD_MIN_A", "0.0"))
# past the tightest point the brake was released at JERK_OUT (0.5 m/s^3): from -2.1 that is 4 s of braking carried on
# through the bend (drive be: 38 mph where 43-44 fit). Release faster once the road no longer asks for braking.
JERK_OUT_EXIT = float(os.getenv("MC_JERK_OUT_EXIT", "0.5"))   # 1.0 -> 0.5 2026-12-20: ease onto the gas (kickdown)
# LOCAL PATCH (2026-12-08, Matt: "map-only turns much too slow"). Calibrated on 1731 back-road bends the comma drove 3+
# times (map vs recorded sharpness, ~/homelab/mapcal): the old range (sharp = max(20 m, 50 m smoothing) x1.05, gentle =
# 20 m / 1.9, cap 1.9) planned a median 84% of the right speed (9 mph slow, 20+ at p90; gentle bends 75%) because 20 m
# smoothing reads every node kink of a roughly drawn road as a sharp bend. The map's 40 m smoothing is right on median
# (real/map p10 0.78, p90 1.47). The camera reads bends within ~10% from 2 s out (median 0.93 at 3 s), so:
#   plan for the 40 m estimate, but never faster than what can still be shed at MAP_CORR_DECEL once the camera sees
#   the bend MAP_CAM_T s ahead, if it is as sharp as the map's p90 (MAP_SHARP_Q); within MAP_CAM_T the camera decides.
MAP_V2 = float(os.getenv("MC_MAP_V2", "1"))
MAP_MID_Q, MAP_SHARP_Q, MAP_GENTLE_Q = 1.0, 1.45, 0.78
# short sharp bends: 40 m smoothing spreads them out (drive b0 @905 m: real R85, 40 m map R~170, 20 m map R~85) and the
# camera can read them late (R260 until 1.5 s out). The sharp end also takes the 20 m reading.
MAP_SHARP_K20 = float(os.getenv("MC_MAP_SHARP_K20", "1"))
# where the 20 m reading is >= MAP_SHORT_RATIO x the 40 m one (3% of bends) the bend is often really short and sharp
# (real/40 m up to 3.6x at p90): plan those for the 20 m sharp speed with only the small DV_FIX camera allowance
MAP_SHORT_RATIO = float(os.getenv("MC_MAP_SHORT_RATIO", "2.0"))
MAP_MID_K20 = float(os.getenv("MC_MAP_MID_K20", "0.7"))   # plan for max(40 m, 0.7 x 20 m): keeps the median, trims the tail
# LOCAL PATCH (2026-12-14): 1.0 -> 0.0 with the per-bend margins (MAP_CONF). The allowance planned faster than the
# sharp end, counting on the camera to correct at 1.0 m/s^2 from MAP_CAM_T - but at 60 mph the camera picks a bend up
# only ~60 m out and the correction came out at -1.5..-1.9 inside the bend (drive cb @29.2 km). The margin is the safety
# now; the plan aims at it. 5 longest drives this week, every road as unrecorded: in-bend braking < -1.2 37 -> 19,
# < -0.8 90 -> 58, curve speed +1.4 mph, 0 over the table.
# LOCAL PATCH (2026-12-15, Matt: minimal braking inside turns): plan the slow-down for a bend so it is done before
# the bends in front of it. Backward pass over the plan: while cornering (lateral accel > INBEND_ALAT at the speed
# carried) only INBEND_DECEL may be shed, so a sharper bend right after a gentler one is braked for before the first.
# The extra early braking this asks for is capped at INBEND_PRE_MAX (when already late, the normal plan decides).
# 2026-12-20: off by default - it had the car at turn speed ~4.5 s before the apex on recorded roads (Matt: crawling
# up to turns); the arrival lead (LEAD_*_T) below does its job.
INBEND_DECEL = float(os.getenv("MC_INBEND_DECEL", "0.0"))    # m/s^2 allowed while cornering; 0 = rule off
INBEND_ALAT = float(os.getenv("MC_INBEND_ALAT", "1.2"))      # m/s^2: counts as cornering
INBEND_PRE_MAX = float(os.getenv("MC_INBEND_PRE_MAX", "1.0"))  # m/s^2: most early braking the rule may ask for
INBEND_PRE_T = float(os.getenv("MC_INBEND_PRE_T", "0.7"))   # s: the early plan aims to be at speed this much sooner
# LOCAL PATCH (2026-12-20, Matt): be at each bend's speed LEAD_REC_T s before it on recorded road, LEAD_MAP_T s on map-only
# road - not much earlier (no crawling along the straight), not later (no braking in the turn). The extra early braking
# this asks for beyond the REACT_T plan is capped at LEAD_PRE_MAX, so a late start never gets harsher than before.
LEAD_REC_T = float(os.getenv("MC_LEAD_REC_T", "1.5"))
LEAD_MAP_T = float(os.getenv("MC_LEAD_MAP_T", "2.5"))
LEAD_PRE_MAX = float(os.getenv("MC_LEAD_PRE_MAX", "1.0"))
# braking while already cornering (camera/plan correction mid-turn): at most MIDTURN_MAX m/s^2, gently ramped, unless
# the turn needs more than MIDTURN_EMERG (then the normal limits apply)
MIDTURN_ALAT = float(os.getenv("MC_MIDTURN_ALAT", "1.2"))
MIDTURN_MAX = float(os.getenv("MC_MIDTURN_MAX", "1.0"))
MIDTURN_EMERG = float(os.getenv("MC_MIDTURN_EMERG", "2.0"))
# coasting into a bend: lift off only as much as needed (coasting harder than needed had the car crawl to the bend)
COAST_EXACT = os.getenv("MC_COAST_EXACT", "1") == "1"
# LOCAL PATCH (2026-12-22, drives 10c/10d near Amsterdam: hard braking 50 -> 29 mph on straight roads): a map-only
# bend close ahead that the camera does not see at all is not the road being driven (a zig-zag map line read as a sharp
# short bend; for a GPS fix the map path took another leg at a junction). Within CAM_VETO_T s, where the map asks for a
# bend more than 1/CAM_VETO_RATIO times sharper than the camera sees, the camera's reading decides there.
CAM_VETO_T = float(os.getenv("MC_CAM_VETO_T", "4.5"))
CAM_VETO_RATIO = float(os.getenv("MC_CAM_VETO_RATIO", "0.3"))
MAP_CORR_DECEL = float(os.getenv("MC_MAP_CORR_DECEL", "0.0"))   # m/s^2 late correction allowed if the bend is sharp
MAP_CAM_T = float(os.getenv("MC_MAP_CAM_T", "2.0"))             # s: camera decides this close on map-only bends
# stock SCC-Vision joining on map-only bends: its predicted lateral accel spikes 2-3x close in (drive cb: 4.4 on a bend
# driven at 1.5) and braked -1.8 down to 33 mph where the map + own camera net had it right. Same margin as on recorded road.
# 2026-12-15: 1.0 (stock joined too easily on traced roads and braked inside bends; 5-drive sim: hard braking 18 -> 7)
WITH_STOCK_MARGIN_V2 = float(os.getenv("MC_WITH_STOCK_MARGIN_V2", "1.0"))
# LOCAL PATCH (2026-12-14, Matt: "rather take a corner with firmer steering than sudden braking"): steer first - map-only
# bends use the car's steering ceiling (A_CEIL 2.2-2.5 via a_lat_at) instead of a 2.1 cap (was 2.1).
MAP_ONLY_CAP_V2 = float(os.getenv("MC_MAP_ONLY_CAP_V2", "9.0"))  # m/s^2 cornering cap on map-only bends (Matt drives 2.0-2.3; 2.2 let 3 short sharp bends reach 2.7 in sims)
SNAP_OK_M, GPS_ACC_OK, FIX_MAX_AGE = 15.0, 15.0, 1.5
# LOCAL PATCH (2026-12-14, Matt: unfamiliar roads all over eastern NY - "smooth and controlled but not slow"; Route 22
# Petersburgh planned ~47 mph for R450 bends). Per-bend map confidence instead of one margin (MAP_SHARP_Q 1.45 + the
# 20 m reading) everywhere: the margin depends on how trustworthy the map line is there - road class, map-point
# spacing, points near the bend, zig-zag, short tight bend (map_margins.json, fitted on 6173 recorded bends across all
# drives, ~/homelab/mapcal/rt/confidence.py, 90th percentile of real/map, checked on held-out areas): ~x1.15-1.2 on
# clean state/county lines, ~x1.3-1.4 on town roads, x2-5 on sparse / zig-zag / short-tight ones. Only OSM-line
# features: works in any state. MC_MAP_CONF=0 -> the previous rule.
MAP_CONF = os.getenv("MC_MAP_CONF", "1") == "1"
MAP_CONF_MID_K20 = float(os.getenv("MC_MAP_CONF_MID_K20", "0.0"))
TRACED_READ = os.getenv("MC_TRACED_READ", "1") == "1"   # mid plan from the 40 m reading alone on trusted lines
_MARGINS = None


def _margins():
  global _MARGINS
  if _MARGINS is None:
    import json
    try:
      with open(os.getenv("SP_MAP_MARGINS", os.path.join(os.path.dirname(os.path.abspath(__file__)), "map_margins.json"))) as f:
        _MARGINS = json.load(f)
    except (OSError, ValueError):
      _MARGINS = {}
  return _MARGINS


def map_margin(cls, sp, npts, zig, short_ratio):
  """per-point planning margin on the map's 40 m reading (>= 1), NaN where the table has nothing (not classes 2-5)."""
  t = _margins()
  if not t:
    return np.full(len(cls), np.nan)
  g = t.get("_global", 1.4)
  out = np.full(len(cls), np.nan)
  spb = np.digitize(sp, [25.0, 45.0])
  for i in range(len(cls)):
    c = int(cls[i])
    if not 2 <= c <= 5:
      continue
    par = c * 10 + int(spb[i])
    leaf = par * 1000 + int(zig[i] >= 0.15) * 100 + int(npts[i] >= 6) * 10 + int(short_ratio[i] >= 1.6)
    out[i] = max(1.0, t.get(str(leaf), t.get("_parent_" + str(par), g)))
  return out
DT = 0.05


class MapCurve:
  def __init__(self, road_ahead=None, threaded=True):
    self.enabled = False
    self.active = False           # this controller is setting the curve speed (stock vision replaced)
    self.map_ok = False
    self.output_v_target = V_CRUISE_UNSET
    self.output_a_target = 0.0
    self.a_cmd = 0.0
    self.braking = False
    self.exiting = False
    self.why = "init"
    self.coasting = False
    self.a_coast = A_COAST_DEFAULT   # set by the planner each cycle (lift-off decel incl. slope)
    self._odo = 0.0
    self._road = None             # (odo_at_fix, s, k_sharp, k_gentle, path_len, ended_at_junction, snap_dist, mono_t)
    self.with_stock = False
    self.recorded = False
    self.recorded_sure = False
    self.firmness = read_firmness()
    set_firmness(self.firmness)
    self.source = "off"
    self._source_written = None
    self._cam_hist: list[float] = []
    self._frame = 0
    self._ra = road_ahead
    self._threaded = threaded
    self._lock = threading.Lock()
    self._pending = None
    self._evt = threading.Event()
    self._thread = None

  # ---------- road data ----------
  def _road_ahead(self):
    if self._ra is None:
      from openpilot.sunnypilot.selfdrive.controls.lib.road_ahead import RoadAhead
      self._ra = RoadAhead(smooth_m=20.0, extra_smooth=(30.0, 40.0, 50.0, HWY_SMOOTH_M))
    return self._ra

  def _compute(self, lat, lon, bearing, odo_fix, t_fix):
    ra = self._road_ahead()
    ra.memory.maybe_reload(time.monotonic())
    r = ra.update(lat, lon, bearing)
    if r is not None and ra.road_class == 6:
      r = None   # on a ramp: left to the camera (Matt rarely uses cruise on ramps; MADS steering only)
    if r is None:
      return None
    s, k20 = r
    k50 = ra.k_extra.get(50.0, k20)
    k_dir = np.asarray(k50, dtype=float)   # signed (left +): which way each bend goes, for the TURN chip arrow
    if ra.road_class in (0, 1) and HWY_SMOOTH_M in ra.k_extra:
      # highways are drawn as long straight pieces joined by small kinks: measure bends over a long stretch
      k_dir = np.asarray(ra.k_extra[HWY_SMOOTH_M], dtype=float)
      kh = np.abs(ra.k_extra[HWY_SMOOTH_M])
      k_sharp = kh * SHARP_MARGIN
      k_gentle = kh / GENTLE_RATIO
    elif MAP_V2:
      k40 = np.abs(np.asarray(ra.k_extra.get(40.0, k50), dtype=float))
      k_sharp = k40 * MAP_SHARP_Q
      if MAP_SHARP_K20:
        k_sharp = np.maximum(k_sharp, np.abs(k20) * SHARP_MARGIN)
      short = np.abs(k20) >= MAP_SHORT_RATIO * np.maximum(k40, 1e-5)
      k_gentle = np.maximum(k40, MAP_MID_K20 * np.abs(k20)) * MAP_GENTLE_Q   # = plan estimate x MAP_GENTLE_Q
      lq = getattr(ra, "line_q", None)
      if MAP_CONF and lq is not None and len(lq["cls"]) == len(s):
        mg = map_margin(lq["cls"], lq["sp"], lq["npts"], lq["zig"], np.abs(k20) / np.maximum(k40, 1e-5))
        ok = np.isfinite(mg)
        k_sharp = np.where(ok, k40 * np.nan_to_num(mg, nan=1.0), k_sharp)
        k_gentle = np.where(ok, np.maximum(k40, MAP_CONF_MID_K20 * np.abs(k20)) * MAP_GENTLE_Q, k_gentle)
        # LOCAL PATCH (2026-12-15): LiDAR-traced lines are already smooth - read over TRACED_READ_M (30 m; 40 m
        # smoothed them twice: 1830 recorded bends on traced roads, within 20%: 40 m 77%, 30 m 80%; too gentle 17 -> 11%)
        # with their own margin per class (map_margins.json _traced_<cls>, 88th percentile of real/traced)
        tr = lq.get("traced")
        if TRACED_READ and tr is not None and len(tr) == len(s) and np.any(tr):
          kt = np.abs(np.asarray(ra.k_extra.get(30.0, k40), dtype=float))
          mt = np.array([_margins().get(f"_traced_{int(c)}", _margins().get("_traced_global", 1.25)) for c in lq["cls"]])
          k_sharp = np.where(tr, kt * mt, k_sharp)
          k_gentle = np.where(tr, kt * MAP_GENTLE_Q, k_gentle)
          short = np.where(tr, False, short)
    else:
      k_sharp = np.maximum(np.abs(k20), np.abs(k50)) * SHARP_MARGIN
      k_gentle = np.abs(k20) / GENTLE_RATIO
    if not (MAP_V2 and ra.road_class not in (0, 1)):
      short = np.zeros(len(s), dtype=bool)
    mem = np.zeros(len(s), dtype=bool)
    mem_sure = np.zeros(len(s), dtype=bool)   # measured on enough separate drives to outrank the camera
    mem_trust = np.full(len(s), CAM_MEM_TRUST)   # camera decides beyond this x the recorded bend
    if ra.k_mem is not None and len(ra.k_mem) == len(s):
      mem = np.isfinite(ra.k_mem)
      n_mem = getattr(ra, "n_mem", None)
      c_mem = getattr(ra, "c_mem", None)
      if n_mem is not None and len(n_mem) == len(s):
        many = n_mem >= CAM_MEM_MIN_PASSES
        clean = np.asarray(c_mem, dtype=bool) if (ONE_CLEAN and c_mem is not None and len(c_mem) == len(s)) else False
        mem_sure = mem & (many | clean)
        mem_trust = np.where(many, CAM_MEM_TRUST, CAM_MEM_TRUST_FEW)
      k_sharp = np.where(mem, np.nan_to_num(ra.k_mem) * MEM_SHARP, k_sharp)
      k_gentle = np.where(mem, np.nan_to_num(ra.k_mem) / MEM_GENTLE, k_gentle)
    return (odo_fix, s, k_sharp, k_gentle, float(s[-1]), ra.ended_at_junction, ra.snap_dist, t_fix, mem, mem_sure, k_dir,
            bool(ra.road_class in (0, 1)), short & ~mem,
            np.asarray(ra.a_steer, dtype=float) if getattr(ra, "a_steer", None) is not None and len(ra.a_steer) == len(s)
            else np.full(len(s), np.inf), mem_trust)

  def _worker(self):
    while True:
      self._evt.wait(); self._evt.clear()
      with self._lock:
        job = self._pending; self._pending = None
      if job is None:
        continue
      try:
        res = self._compute(*job)
      except Exception:
        res = None
      with self._lock:
        self._road = res

  def feed_gps(self, lat, lon, bearing, accuracy, has_fix, t_mono):
    """Called with each GPS fix; recomputes the road ahead at ~2 Hz (in a background thread on the car)."""
    if not (self.enabled and has_fix and accuracy < GPS_ACC_OK):
      return
    if self._frame % 10 != 0:   # planner runs at 20 Hz: every 0.5 s
      return
    job = (lat, lon, bearing, self._odo, t_mono)
    if not self._threaded:
      self._road = self._compute(*job)
      return
    if self._thread is None:
      self._thread = threading.Thread(target=self._worker, daemon=True, name="map_curve")
      self._thread.start()
    with self._lock:
      self._pending = job
    self._evt.set()

  def set_road(self, road):
    """Simulation hook: inject a precomputed road-ahead result."""
    self._road = road

  def reset(self, a_ego=0.0):
    self.active = self.braking = self.exiting = self.coasting = False
    self.a_cmd = a_ego
    self.output_v_target = V_CRUISE_UNSET
    self.output_a_target = a_ego

  # ---------- control ----------
  def publish_source(self):
    """LOCAL PATCH (2026-12-08, Matt): driving-screen indicator, engaged or not: 'recorded' (the road just ahead was
    learned from your own drives) / 'map' (map road lines only) / 'off' (feature off, no GPS or no road match = hidden).
    A new state must hold SOURCE_HOLD_S before it is shown (no flicker at the ends of recorded stretches)."""
    src = "off"
    road = self._road
    if self.enabled and road is not None and time.monotonic() - road[7] <= FIX_MAX_AGE and road[6] <= SNAP_OK_M:
      s, mem = road[1], (road[8] if len(road) > 8 else np.zeros(len(road[1]), dtype=bool))
      d = s - (self._odo - road[0])
      near = (d > -5.0) & (d <= max(100.0, getattr(self, "_v_ego", 0.0) * 5.0))
      src = "recorded" if (near.any() and np.mean(mem[near]) >= 0.8) else "map"
    now = time.monotonic()
    if src != getattr(self, "_src_cand", None):
      self._src_cand, self._src_t = src, now
    if src != self.source and now - self._src_t >= SOURCE_HOLD_S:
      self.source = src
    if self.source != self._source_written:
      try:
        with open(SOURCE_FILE + ".tmp", "w") as f:
          f.write(self.source)
        os.replace(SOURCE_FILE + ".tmp", SOURCE_FILE)
        self._source_written = self.source
      except OSError:
        pass

  @staticmethod
  def _inbend_envelope(d, v_allow, k):
    """highest speed at each point that still reaches every later point's allowed speed when only INBEND_DECEL can be
    shed while cornering (and any amount on straights)"""
    # below v_c = sqrt(INBEND_ALAT / k) the car isn't really cornering and may slow freely; above it only INBEND_DECEL
    # (plain Python floats: runs every planner cycle, numpy scalar math in this loop cost ~10x more)
    w = (np.asarray(v_allow, dtype=float) ** 2).tolist()
    v_c2 = (INBEND_ALAT / np.maximum(np.asarray(k, dtype=float), 1e-6)).tolist()
    b2 = (2.0 * INBEND_DECEL * np.diff(d)).tolist()
    for i in range(len(w) - 2, -1, -1):
      wi = max(w[i + 1], v_c2[i]) + b2[i]
      if wi < w[i]:
        w[i] = wi
    return np.sqrt(np.array(w))

  @staticmethod
  def _plan(k_sharp, k_gentle, mem, hwy, v_ego, short=None, a_steer=None):
    """per point: (v_sharp, v_gentle, v_allow, cap_pts, v2_pts). v2_pts = map-only back-road points planned the
    calibrated way (MAP_V2); elsewhere the earlier rules."""
    v2 = (~mem) & (not hwy) & bool(MAP_V2)
    cap_pts = np.where(mem, np.inf, np.where(v2, MAP_ONLY_CAP_V2, MAP_ONLY_CAP))
    if a_steer is not None:   # LOCAL PATCH (2026-12-11): bends where steering ran out before -> their learned limit
      cap_pts = np.minimum(cap_pts, a_steer)
    v_sharp = curve_speed(k_sharp, 0.0, cap_pts)
    v_gentle = curve_speed(k_gentle, 0.0, cap_pts)
    v_allow = np.minimum(0.5 * (v_sharp + v_gentle), v_sharp + DV_FIX)
    if v2.any():
      v_mid = curve_speed(k_gentle * (MAP_MID_Q / MAP_GENTLE_Q), 0.0, cap_pts)   # k_gentle = plan estimate x MAP_GENTLE_Q
      v_corr = np.sqrt(v_sharp ** 2 + 2.0 * MAP_CORR_DECEL * max(v_ego, 1.0) * MAP_CAM_T)
      v_allow = np.where(v2, np.minimum(v_mid, v_corr), v_allow)
      if short is not None:
        v_allow = np.where(v2 & short, np.minimum(v_allow, v_sharp + DV_FIX), v_allow)
    return v_sharp, v_gentle, v_allow, cap_pts, v2

  def _cam_blend(self, v_allow, v_gentle, cap_pts, v2, d, v_ego, cam_d, cam_k):
    """map-only bends MAP_CAM_T..CAM_BLEND_T s ahead: blend the camera's speed into the plan, share 0 at CAM_BLEND_T
    growing linearly to 1 at MAP_CAM_T (where the camera alone decides), never above the range's gentle end."""
    if not (CAM_BLEND_T > MAP_CAM_T) or not len(cam_d) or not v2.any():
      return v_allow
    t = d / max(v_ego, 1.0)
    bz = v2 & (t >= MAP_CAM_T) & (t < CAM_BLEND_T) & (d <= cam_d[-1])
    if not bz.any():
      return v_allow
    kc = np.interp(d[bz], cam_d, cam_k) * self._cam_scale(t[bz])
    vc = curve_speed(kc, 0.0, cap_pts[bz])
    w = (CAM_BLEND_T - t[bz]) / (CAM_BLEND_T - MAP_CAM_T)
    v_allow = v_allow.copy()
    vb = (1.0 - w) * v_allow[bz] + w * vc
    v_allow[bz] = np.minimum(v_allow[bz], vb) if CAM_BLEND_DOWN else np.minimum(v_gentle[bz], vb)
    return v_allow

  @staticmethod
  def _cam_scale(t):
    """camera reads bends gentler the further out: scale its curvature up by time ahead (1.0 at 0 s, 1.1 at 2 s)"""
    return np.interp(t, ANTICIPATE_T, ANTICIPATE_K)

  def turn_speed(self, v_ego, cam_t, cam_k, k_now, now=None, cam_k_signed=None, k_now_signed=None):
    """LOCAL PATCH (2026-12-04): slowest speed the model plans for the turn(s) within TURN_LOOK_T s ahead (m/s), engaged or
    not, for the driving screen. Same per-point math as update(): recorded/map line + camera close in + the curve being
    driven now; camera only when there is no road match. None if the controller is off or too slow to matter."""
    now = time.monotonic() if now is None else now
    self.turn_dir = 0
    if not self.enabled or v_ego < V_MIN:
      return None
    cam_t = np.asarray(cam_t, dtype=float); cam_k = np.asarray(cam_k, dtype=float)
    cam_d = cam_t * v_ego
    # direction of each candidate: +1 left, -1 right, 0 unknown. LOCAL PATCH (2026-12-05): the TURN chip arrow points
    # the way of the limiting bend. Camera yaw / measured yaw are + = RIGHT (checked against GPS heading on drive bb);
    # map curvature (road_ahead) is + = left.
    cks = None if cam_k_signed is None else np.asarray(cam_k_signed, dtype=float)

    def cam_dir(i):
      return 0 if cks is None or len(cks) != len(cam_k) else -int(np.sign(cks[i]))
    cap_now = np.inf if (getattr(self, "recorded_sure", False) and not CAM_CAP_ALWAYS) else MAP_ONLY_CAP
    v = [(float(curve_speed(k_now, A_NOW - A_MAP, cap_now)), 0 if k_now_signed is None else -int(np.sign(k_now_signed)))]
    if len(cam_k):
      cn = cam_t <= NEAR_T
      if cn.any():
        vc = curve_speed(cam_k[cn], A_CAM - A_MAP, cap_now)
        v.append((float(np.min(vc)), cam_dir(int(np.flatnonzero(cn)[np.argmin(vc)]))))
    with self._lock:
      road = self._road
    if road is not None and now - road[7] <= FIX_MAX_AGE and road[6] <= SNAP_OK_M:
      odo_fix, s, k_sharp, k_gentle = road[:4]
      mem = road[8] if len(road) > 8 else np.zeros(len(s), dtype=bool)
      k_dir = road[10] if len(road) > 10 else np.zeros(len(s))
      d = s - (self._odo - odo_fix)
      sel = (d > -5.0) & (d <= max(v_ego * TURN_LOOK_T, TURN_LOOK_MIN))
      if sel.sum() >= 2:
        d, k_sharp, k_gentle, mem, k_dir = np.maximum(d[sel], 0.0), k_sharp[sel], k_gentle[sel], mem[sel], k_dir[sel]
        hwy = bool(road[11]) if len(road) > 11 else False
        short = road[12][sel] if len(road) > 12 else None
        a_st = road[13][sel] if len(road) > 13 else None
        v_sharp, v_gentle, v_allow, cap_pts, v2 = self._plan(k_sharp, k_gentle, mem, hwy, v_ego, short, a_st)
        near = (d < v_ego * NEAR_T) | (v2 & (d < v_ego * MAP_CAM_T))
        if near.any() and len(cam_d):
          kc = np.interp(d[near], cam_d, cam_k) * np.where(v2[near], self._cam_scale(d[near] / max(v_ego, 1.0)), 1.0)
          vc = curve_speed(kc, 0.0, cap_pts[near])
          ms = road[9][sel][near] if len(road) > 9 else np.zeros(int(near.sum()), dtype=bool)
          tr = road[14][sel][near] if len(road) > 14 else CAM_MEM_TRUST
          vc = np.where(ms & (kc <= k_sharp[near] * tr), np.maximum(vc, v_sharp[near] * MEM_NEAR_FLOOR), vc)
          v_allow[near] = np.minimum(v_gentle[near], vc)
        v_allow = self._cam_blend(v_allow, v_gentle, cap_pts, v2, d, v_ego, cam_d, cam_k)
        i = int(np.argmin(v_allow))
        dr = int(np.sign(k_dir[i])) if abs(k_dir[i]) > 1 / 2000 else 0
        if dr == 0 and len(cam_d) and cks is not None and len(cks) == len(cam_d):   # map ~straight there: ask the camera
          dr = -int(np.sign(np.interp(d[i], cam_d, cks)))
        v.append((float(v_allow[i]), dr))
    elif len(cam_k):   # no road match: what the camera sees out to TURN_LOOK_T
      vc = curve_speed(cam_k, A_CAM - A_MAP, MAP_ONLY_CAP)
      v.append((float(np.min(vc)), cam_dir(int(np.argmin(vc)))))
    best = min(v, key=lambda x: x[0])
    self.turn_dir = best[1]
    return best[0]

  def publish_turn(self, v_turn):
    """writes the turn speed (m/s, or empty) for the driving screen, at most 4x a second."""
    t = time.monotonic()
    if t - getattr(self, "_turn_t", 0.0) < 0.25:
      return
    self._turn_t = t
    try:
      with open(TURN_FILE + ".tmp", "w") as f:
        d = {1: " L", -1: " R"}.get(getattr(self, "turn_dir", 0), "")
        f.write("" if v_turn is None else f"{v_turn:.2f}{d}")
      os.replace(TURN_FILE + ".tmp", TURN_FILE)
    except OSError:
      pass

  def update(self, long_enabled, long_override, v_ego, a_ego, v_cruise, cam_t, cam_k, k_now, stock_pred_lat=0.0, now=None,
             a_lat_limit=None):
    """cam_t/cam_k: camera-predicted curvature (abs, 1/m) vs time ahead (s); stock_pred_lat: stock SCC-Vision's predicted
    max lateral accel. Returns True if this controller is in charge; self.with_stock=True means stock vision's target
    must still be applied as well (camera sees more curve than the map -> map may be wrong here)."""
    self.with_stock = False
    self.recorded = self.recorded_sure = False
    self._frame += 1
    # lateral limits: back roads use the fixed ones; on highways the caller passes curve_learned's learned limit
    # (a_lat_limit is accepted for compatibility; the speed-dependent A_LAT table is used on every road)
    now = time.monotonic() if now is None else now
    self._v_ego = v_ego
    if self._frame % 20 == 1:
      self.enabled = os.path.exists(FLAG)
      self.firmness = read_firmness()
      set_firmness(self.firmness)
    self._odo += v_ego * DT

    with self._lock:
      road = self._road
    self.map_ok = False
    if not self.enabled or not long_enabled or long_override or not (V_MIN <= v_ego <= V_MAX):
      self.why = "off" if not self.enabled else "not engaged/override/speed"
      self.reset(a_ego); return False
    if road is None or now - road[7] > FIX_MAX_AGE or road[6] > SNAP_OK_M:
      self.why = "no road match"
      self.reset(a_ego); return False
    odo_fix, s, k_sharp, k_gentle, path_len, ended_junction, _, _ = road[:8]
    mem = road[8] if len(road) > 8 else np.zeros(len(s), dtype=bool)
    mem_sure = road[9] if len(road) > 9 else np.zeros(len(s), dtype=bool)
    hwy = bool(road[11]) if len(road) > 11 else False
    shift = self._odo - odo_fix
    d = s - shift
    sel = d > -5.0
    short = road[12][sel] if len(road) > 12 else None
    a_st = road[13][sel] if len(road) > 13 else None
    m_tr = road[14][sel] if len(road) > 14 else np.full(int(sel.sum()), CAM_MEM_TRUST)
    d, k_sharp, k_gentle, mem, mem_sure = np.maximum(d[sel], 0.0), k_sharp[sel], k_gentle[sel], mem[sel], mem_sure[sel]
    near_mem = d <= max(100.0, v_ego * 5.0)
    self.recorded = bool(near_mem.any() and np.mean(mem[near_mem]) >= 0.8)
    # the bends just ahead were measured on CAM_MEM_MIN_PASSES+ drives: only then may the camera net relax to the plan
    self.recorded_sure = bool(near_mem.any() and np.mean(mem_sure[near_mem]) >= 0.8)
    if len(d) < 4:
      self.why = "path too short"; self.reset(a_ego); return False
    look = v_ego * 8.0
    if ended_junction and path_len - shift < look:
      self.why = "junction ahead"; self.reset(a_ego); return False

    cam_t = np.asarray(cam_t, dtype=float); cam_k = np.asarray(cam_k, dtype=float)
    cam_d = cam_t * v_ego
    # the map is normally the more cautious source; if the camera sees MORE curve ahead than the map does, the map may
    # be wrong here (badly drawn bend, other road): let stock vision brake as well
    horizon = d <= v_ego * 6.0
    map_pred_lat = float(k_sharp[horizon].max() if horizon.any() else 0.0) * v_ego ** 2
    margin = MEM_WITH_STOCK_MARGIN if self.recorded else (WITH_STOCK_MARGIN_V2 if (MAP_V2 and not hwy) else WITH_STOCK_MARGIN)
    self.with_stock = stock_pred_lat > map_pred_lat + margin
    self.map_ok = True

    # LOCAL PATCH (2026-12-04, Best Road): the camera's 1.5-4 s safety net boosted its reading up to 1.25x and, on bends
    # the memory had right, demanded -1.9 m/s^2 at turn-in. On recorded road where camera and memory roughly agree
    # (camera <= CAM_MEM_TRUST x memory) that range now plans on their average (never below the memory), unboosted,
    # with the normal cornering table. Within 1.5 s the camera keeps its full caution (it is accurate close in and
    # catches bends the memory smoothed), as does everything off recorded road or where the camera sees much more.
    cam_trust = np.zeros(len(cam_k), dtype=bool)
    cam_k_b = cam_k
    if len(cam_k) and mem_sure.any():
      k_mem_cam = np.interp(cam_d, d, k_sharp)
      mem_cam = np.interp(cam_d, d, mem_sure.astype(float)) >= 0.99   # well-measured bends only (CAM_MEM_MIN_PASSES)
      cam_trust = (cam_d <= d[-1]) & mem_cam & (cam_k <= k_mem_cam * np.interp(cam_d, d, m_tr))
      # 1.5-4 s ahead: average with the memory (no anticipation boost); within 1.5 s the camera's own reading decides
      cam_k_b = np.where(cam_trust & (cam_t > NEAR_T), np.maximum(k_mem_cam, 0.5 * (k_mem_cam + cam_k)), cam_k)

    def cam_speed(sel, k):   # camera-based speed: fair limits where blended (1.5-4 s, trusted), cautious elsewhere
      fair = curve_speed(k, 0.0, np.inf)
      cautious = curve_speed(k, A_CAM - A_MAP, cap_now)
      return np.where(cam_trust[sel] & (cam_t[sel] > NEAR_T), fair, cautious)

    # per-point allowed speed from the range
    v_sharp, v_gentle, v_allow, cap_pts, v2 = self._plan(k_sharp, k_gentle, mem, hwy, v_ego, short, a_st)
    cap_now = np.inf if (self.recorded_sure and not CAM_CAP_ALWAYS) else \
      (MAP_ONLY_CAP_V2 - (A_CAM - A_MAP) if (MAP_V2 and not hwy) else MAP_ONLY_CAP)
    if a_st is not None and np.isfinite(a_st[d <= 15.0]).any():   # in a bend where steering ran out before
      cap_now = min(cap_now, float(np.min(a_st[d <= 15.0])))
    # LOCAL PATCH (2026-12-05, drive bb flag 1, Rt 66 / Averill Park Rd R128): on recorded road the bend is measured;
    # plan the approach for its sharp speed (what the camera check asks for 1.5-4 s out) instead of the sharp/gentle
    # average + DV_FIX, which left a few mph for a late, firmer step at turn-in.
    if MEM_PLAN_SHARP:
      v_allow = np.where(mem, v_sharp, v_allow)
    near = (d < v_ego * NEAR_T) | (v2 & (d < v_ego * MAP_CAM_T))   # map-only (calibrated): camera decides from MAP_CAM_T
    if near.any():
      k_cam_at = np.interp(d[near], cam_d, cam_k_b) if len(cam_d) else np.zeros(near.sum())
      k_cam_at = k_cam_at * np.where(v2[near], self._cam_scale(d[near] / max(v_ego, 1.0)), 1.0)
      v_cam = curve_speed(k_cam_at, 0.0, cap_pts[near])
      sure = mem_sure[near] & (k_cam_at <= k_sharp[near] * m_tr[near])   # well-known bend, camera roughly agrees
      v_cam = np.where(sure, np.maximum(v_cam, v_sharp[near] * MEM_NEAR_FLOOR), v_cam)
      v_allow[near] = np.minimum(v_gentle[near], v_cam)      # camera decides within (or below) the range
    v_allow = self._cam_blend(v_allow, v_gentle, cap_pts, v2, d, v_ego, cam_d, cam_k)
    if CAM_VETO_T > 0.0 and len(cam_d):
      vz = ~mem & (d < v_ego * CAM_VETO_T) & (d <= cam_d[-1])
      if vz.any():
        k_cam_v = np.interp(d[vz], cam_d, cam_k)
        gross = k_cam_v < CAM_VETO_RATIO * k_gentle[vz]
        if gross.any():
          idx = np.flatnonzero(vz)[gross]
          v_allow[idx] = np.maximum(v_allow[idx], curve_speed(k_cam_v[gross], 0.0, cap_pts[idx]))
    # camera's own near-range points (curves the map may lack) and the curvature being driven now
    cn = cam_t <= NEAR_T
    v_cam_pts = cam_speed(cn, cam_k_b[cn]) if cn.any() else np.array([V_CRUISE_UNSET])
    v_now = float(curve_speed(k_now, A_NOW - A_MAP, cap_now))
    # camera mid range as a safety net for a map that draws a bend too gently: required decel, blip-filtered
    cm = (cam_t > NEAR_T) & (cam_t <= MID_T)
    a_cam_mid = 0.0
    if cm.any():
      k_mid = np.where(cam_trust[cm], cam_k_b[cm], cam_k[cm] * np.interp(cam_t[cm], ANTICIPATE_T, ANTICIPATE_K))
      # LOCAL PATCH (2026-12-05, drive bb flag 1: -1.73 brake tap at turn-in, 35 mph where 38 fits): where the bend ahead
      # is recorded (any number of drives) the safety net uses the sharper of the memory and the raw camera (no far-
      # reading boost, which is for map-only bends drawn too gently), judged with the same cornering limits the plan
      # uses there - the cautious 2.1 cap made net and plan disagree by ~2 mph on every 1-2-drive bend.
      mem_mid = np.zeros(int(cm.sum()), dtype=bool)
      if MID_MEM_NOBOOST and mem.any():
        mem_mid = (cam_d[cm] <= d[-1]) & (np.interp(cam_d[cm], d, mem.astype(float)) >= 0.99)
        k_mem_mid = np.interp(cam_d[cm], d, k_sharp)
        k_mid = np.where(mem_mid & ~cam_trust[cm], np.maximum(cam_k[cm], k_mem_mid), k_mid)
      v_mid = cam_speed(cm, k_mid)
      if mem_mid.any():
        v_mid = np.where(mem_mid, curve_speed(k_mid, 0.0, np.inf), v_mid)
      dm = np.maximum(cam_d[cm] - v_ego * REACT_T, max(v_ego, 1.0))
      a_cam_mid = float(np.min((v_mid ** 2 - v_ego ** 2) / (2.0 * dm)))
    self._cam_hist.append(a_cam_mid)
    if len(self._cam_hist) > CAM_PERSIST:
      self._cam_hist.pop(0)
    a_cam_mid = max(self._cam_hist)       # must persist for CAM_PERSIST frames

    # distance left to slow down; at least 1 s worth, so points already reached ask for (v_allow - v) per second
    # instead of an extreme deceleration
    d_floor = max(v_ego * 1.0, 1.0)
    d_eff = np.maximum(d - v_ego * REACT_T, d_floor)
    a_need_pts = (v_allow ** 2 - v_ego ** 2) / (2.0 * d_eff)
    a_env = 0.0
    if INBEND_DECEL > 0.0 and len(d) > 2:
      v_env = self._inbend_envelope(d, v_allow, 0.5 * (k_sharp + k_gentle))
      d_pre = np.maximum(d - v_ego * (REACT_T + INBEND_PRE_T), d_floor)
      a_env = float(np.min(((v_env ** 2 - v_ego ** 2) / (2.0 * d_pre))[d <= v_ego * BRAKE_HORIZON_T + v_ego ** 2 / (2.0 * PLAN_DECEL)]))
    # LOCAL PATCH (2026-12-04, Best Road): a slow bend far down the road (1-2 km) used to keep "braking" alive at -0.01
    # after a sharp turn, so the car never sped back up. Only bends within braking reach count.
    in_reach = d <= v_ego * BRAKE_HORIZON_T + v_ego ** 2 / (2.0 * PLAN_DECEL)
    a_need = float(np.min(a_need_pts[in_reach])) if in_reach.any() else 0.0
    if a_env < a_need:   # finish slowing before the bends in front of the slow one (capped, see INBEND_PRE_MAX)
      a_need = min(a_need, max(a_env, -INBEND_PRE_MAX))
    a_lead = None
    if LEAD_PRE_MAX > 0.0 and in_reach.any():   # be at speed LEAD_*_T s before each point (capped extra braking)
      lead = np.where(mem, LEAD_REC_T, LEAD_MAP_T)
      d_lead = np.maximum(d - v_ego * lead, d_floor)
      a_lead = float(np.min(((v_allow ** 2 - v_ego ** 2) / (2.0 * d_lead))[in_reach]))
      if a_lead < a_need:
        a_need = min(a_need, max(a_lead, -LEAD_PRE_MAX))
    # LOCAL PATCH (2026-12-14): which check asks for the braking (map_curve log 'lim', screen turn speed comparison)
    lim = {"plan": a_need}
    if a_lead is not None:
      lim["lead"] = a_lead
    if in_reach.any():
      ip = int(np.flatnonzero(in_reach)[np.argmin(a_need_pts[in_reach])])
      lim["plan_d"], lim["plan_v"] = float(d[ip]), float(v_allow[ip])
    if cn.any():
      dc = np.maximum(cam_d[cn] - v_ego * REACT_T, d_floor)
      lim["cam_near"] = float(np.min((v_cam_pts ** 2 - v_ego ** 2) / (2.0 * dc)))
      a_need = min(a_need, lim["cam_near"])
    lim["cam_mid"] = a_cam_mid
    a_need = min(a_need, a_cam_mid)
    if v_ego > v_now:
      lim["now"] = (v_now - v_ego) / 1.0
      a_need = min(a_need, lim["now"])
    self.limiter = min((k for k in ("plan", "lead", "cam_near", "cam_mid", "now") if k in lim), key=lambda k: lim[k])
    self.lim_dbg = lim
    v_lim_now = float(min(np.min(np.sqrt(v_allow ** 2 + 2 * EXIT_DECEL * d_eff)), v_now, np.min(v_cam_pts)))
    v_hold = float(min(np.min(np.sqrt(v_allow ** 2 + 2 * EXIT_DECEL * np.maximum(d_eff - v_ego * HOLD_NEAR_T, 0.0))),
                       v_now, np.min(v_cam_pts))) if HOLD_FOR_BEND else V_CRUISE_UNSET

    holding = False
    a_c = float(np.clip(self.a_coast, -0.6, -0.15))
    rec_pt = bool(in_reach.any() and mem[int(np.flatnonzero(in_reach)[np.argmin(a_need_pts[in_reach])])]) and \
      self.limiter in ("plan", "lead")
    start_th = START_DECEL_REC if (rec_pt and START_DECEL_REC >= 0.0) else START_DECEL
    coast_th = COAST_START_REC if (rec_pt and COAST_START_REC >= 0.0) else COAST_START
    coast_ok = (a_need < -coast_th and lim.get("plan_d", 1e9) <= max(v_ego, 1.0) * COAST_T_MAX) or \
               (self.coasting and a_need < -0.5 * coast_th)
    if a_need < -start_th or (self.braking and a_need < -STAY_DECEL):
      self.braking, self.exiting, self.coasting = True, False, False
      target_a = max(a_need, A_MIN)
    elif self.braking or self.exiting:
      # past the tightest point: ease back up toward the set speed (hold while the road still limits us)
      self.braking = self.coasting = False
      self.exiting = v_ego < v_cruise - 0.5
      target_a = float(np.clip((min(v_cruise, v_lim_now) - v_ego) / 2.0, 0.0, A_OUT)) if self.exiting else 0.0
    elif coast_ok:
      # lift off the gas into the bend; brake gently only for what coasting can't do
      self.coasting = True
      target_a = max(a_need if COAST_EXACT else min(a_c, a_need), A_MIN)
    elif HOLD_FOR_BEND and v_hold < min(v_cruise, V_CRUISE_UNSET) - HOLD_MARGIN and v_hold < v_ego + A_OUT * 2.0:
      # a bend ahead limits how fast we may get: don't speed up past what lets us be at its speed HOLD_NEAR_T s before it
      holding = True
      self.coasting = False
      target_a = float(np.clip((v_hold - v_ego) / 2.0, HOLD_MIN_A, A_OUT))
    else:
      self.why = "clear road"
      self.reset(a_ego); return True     # map in charge, nothing to do: stock vision stays replaced

    cornering = abs(k_now) * v_ego ** 2 > MIDTURN_ALAT
    if cornering and target_a < 0.0 and a_need > -MIDTURN_EMERG:
      target_a = max(target_a, -MIDTURN_MAX)
    if target_a < self.a_cmd:
      jerk = JERK_IN_URGENT if (target_a < self.a_cmd - 0.5 and not (cornering and a_need > -MIDTURN_EMERG)) else JERK_IN
      self.a_cmd = max(target_a, self.a_cmd - jerk * DT)
    else:
      jerk_out = JERK_OUT_EXIT if (self.exiting and target_a >= 0.0 and self.a_cmd < 0.0) else JERK_OUT
      self.a_cmd = min(target_a, self.a_cmd + jerk_out * DT)
    self.active = True
    self.why = "braking" if self.braking else ("exiting" if self.exiting else ("coasting" if self.coasting else "holding"))
    self.output_v_target = max(v_ego + self.a_cmd * 1.0, 0.0)
    self.output_a_target = self.a_cmd
    if not self.braking and not self.exiting and not holding and not self.coasting:
      self.active = False
      self.output_v_target = V_CRUISE_UNSET
    return True
