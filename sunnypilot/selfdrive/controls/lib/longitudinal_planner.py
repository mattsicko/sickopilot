"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

import os
import time

import numpy as np

from cereal import messaging, custom
from opendbc.car import structs
from openpilot.common.constants import CV
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.selfdrive.controls.lib.measured_curvature import measured_curvature
VisionState = custom.LongitudinalPlanSP.SmartCruiseControl.VisionState  # LOCAL PATCH
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.sunnypilot.selfdrive.controls.lib.dec.dec import DynamicExperimentalController
from openpilot.sunnypilot.selfdrive.controls.lib.e2e_alerts_helper import E2EAlertsHelper
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.smart_cruise_control import SmartCruiseControl
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_assist import SpeedLimitAssist
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_resolver import SpeedLimitResolver, gps_fix_ok
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
from openpilot.sunnypilot.models.helpers import get_active_bundle

DecState = custom.LongitudinalPlanSP.DynamicExperimentalControl.DynamicExperimentalControlState
LongitudinalPlanSource = custom.LongitudinalPlanSP.LongitudinalPlanSource


LEAD_SEED_MIN_M = 50.0   # m  } car ahead within max(these): curve/limit targets can't seed a softer MPC start
LEAD_SEED_T = 4.0        # s  }


STOCK_EMERG_DV = float(os.getenv("SP_STOCK_EMERG_DV", "4.5"))   # m/s: stock vision cut this big = emergency, not capped
try:
  from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.map_curve import MIDTURN_ALAT as MC_MIDTURN_ALAT, \
    MIDTURN_MAX as MC_MIDTURN_MAX
except Exception:   # map_curve missing: the cap is never reached (only used when map_curve runs)
  MC_MIDTURN_ALAT, MC_MIDTURN_MAX = 1.2, 1.0


class LongitudinalPlannerSP:
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP, mpc):
    self.events_sp = EventsSP()
    self.resolver = SpeedLimitResolver()
    self.dec = DynamicExperimentalController(CP, mpc)
    self.scc = SmartCruiseControl()
    # LOCAL PATCH (sickopilot): curve speed from learned steering capability (flag curve_learned; shadow otherwise)
    try:
      from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.curve_learned import CurveSpeedLearned
      self.curve = CurveSpeedLearned(CP)
    except Exception:
      self.curve = None
    try:  # LOCAL PATCH (sickopilot): drive at your own speed for each posted limit
      from openpilot.sunnypilot.selfdrive.controls.lib.limit_speed import LimitSpeed
      self.limit_speed = LimitSpeed()
    except Exception:
      self.limit_speed = None
    try:  # LOCAL PATCH (sickopilot): back-road curve speed from offline road lines + camera (flag map_curve)
      from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.map_curve import MapCurve
      self.map_curve = MapCurve()
    except Exception:
      self.map_curve = None
    self.resolver = SpeedLimitResolver()
    self.sla = SpeedLimitAssist(CP, CP_SP)
    self.generation = int(model_bundle.generation) if (model_bundle := get_active_bundle()) else None
    self.source = LongitudinalPlanSource.cruise
    self.e2e_alerts_helper = E2EAlertsHelper()

    self.output_v_target = 0.
    self.output_a_target = 0.

  @property
  def mlsim(self) -> bool:
    # If we don't have a generation set, we assume it's default model. Which as of today are mlsim.
    return bool(self.generation is None or self.generation >= 11)

  def get_mpc_mode(self) -> str | None:
    if not self.dec.active():
      return None

    return self.dec.mode()

  def update_targets(self, sm: messaging.SubMaster, v_ego: float, a_ego: float, v_cruise: float) -> tuple[float, float]:
    CS = sm['carState']
    v_cruise_cluster_kph = min(CS.vCruiseCluster, V_CRUISE_MAX)
    v_cruise_cluster = v_cruise_cluster_kph * CV.KPH_TO_MS

    long_enabled = sm['carControl'].enabled
    long_override = sm['carControl'].cruiseControl.override

    # Smart Cruise Control
    self.scc.update(sm, long_enabled, long_override, v_ego, a_ego, v_cruise)
    vision_v, vision_a = self.scc.vision.output_v_target, self.scc.vision.output_a_target
    if self.curve is not None:
      try:
        self.curve.update(sm, long_enabled, long_override, v_ego, a_ego)
        self.curve.shadow_log(v_ego, v_cruise, self.scc.vision.is_active, vision_v)
        if self.curve.overrides_stock():  # highway only; below ~55 mph stock SCC-Vision stays in charge
          vision_v, vision_a = self.curve.output_v_target, self.curve.output_a_target
      except Exception:
        cloudlog.exception("curve_learned failed; using stock SCC-V")
        self.curve = None
    map_v, map_a = self.scc.map.output_v_target, self.scc.map.output_a_target
    # LOCAL PATCH (sickopilot, 2026-12-07, Matt): stock SCC-Map reads the last SAVED GPS position with no fix check, so
    # after a cold start it braked (to 29 mph, -1.3 m/s^2) for a bend at yesterday's parking spot on every engage while
    # the car was on a straight road. Only use it with a live, accurate fix.
    gps_svc = 'gpsLocationExternal' if 'gpsLocationExternal' in sm.data else 'gpsLocation'
    if not gps_fix_ok(sm, gps_svc):
      map_v, map_a = V_CRUISE_UNSET, a_ego
    if self.map_curve is not None:
      try:
        # highway: curve_learned (camera + learned limit) is in charge; the map / bend memory runs alongside with the
        # same learned steering limit and the lower target wins. Below highway speed it replaces stock vision.
        highway = bool(self.curve is not None and self.curve.overrides_stock())
        gps = sm['gpsLocationExternal'] if 'gpsLocationExternal' in sm.data else sm['gpsLocation']
        self.map_curve.feed_gps(gps.latitude, gps.longitude, gps.bearingDeg, gps.horizontalAccuracy, gps.hasFix,
                                time.monotonic())
        md = sm['modelV2']
        cam_t = np.asarray(md.orientationRate.t)
        cam_k = np.abs(np.asarray(md.orientationRate.z)) / np.maximum(np.asarray(md.velocity.x), 1.0)
        sel = cam_t <= 7.0
        in_charge = self.map_curve.update(long_enabled, long_override, v_ego, a_ego, v_cruise, cam_t[sel], cam_k[sel],
                                          measured_curvature(sm, v_ego), self.scc.vision.max_pred_lat_acc,
                                          a_lat_limit=self.curve.limit_used if highway else None)
        if in_charge and highway:
          if self.map_curve.active and self.map_curve.output_v_target < vision_v:
            vision_v, vision_a = self.map_curve.output_v_target, self.map_curve.output_a_target
          map_v, map_a = V_CRUISE_UNSET, a_ego
        elif in_charge:  # map knows the road ahead: replaces stock vision + map curve logic
          mc_v, mc_a = (self.map_curve.output_v_target, self.map_curve.output_a_target) if self.map_curve.active \
            else (V_CRUISE_UNSET, a_ego)
          if not (self.map_curve.with_stock and vision_v < mc_v):  # camera sees more curve than the map: stock may brake too
            vision_v, vision_a = mc_v, mc_a
          elif abs(measured_curvature(sm, v_ego)) * v_ego ** 2 > MC_MIDTURN_ALAT and vision_v > v_ego - STOCK_EMERG_DV:
            # LOCAL PATCH (2026-12-22, Matt: no braking inside turns; drive 111 8.4 km recorded S-bend: stock braked
            # -1.4 in the bend, sim -> -0.85 with this): while cornering, stock joining in gets map_curve's mid-turn
            # cap (MIDTURN_MAX) unless it wants more than STOCK_EMERG_DV (~10 mph) off right away
            vision_v, vision_a = max(vision_v, v_ego - MC_MIDTURN_MAX), max(vision_a, -MC_MIDTURN_MAX)
          map_v, map_a = V_CRUISE_UNSET, a_ego
        self._map_curve_log(v_ego)
        self.map_curve.publish_source()
        try:  # LOCAL PATCH: planned turn speed for the driving screen (shown engaged or not)
          cam_ks = np.asarray(md.orientationRate.z) / np.maximum(np.asarray(md.velocity.x), 1.0)   # signed, + = right
          k_now_s = float(sm['livePose'].angularVelocityDevice.z) / max(v_ego, 1.0) if sm.valid['livePose'] else None
          self.map_curve.publish_turn(self.map_curve.turn_speed(v_ego, cam_t[sel], cam_k[sel], measured_curvature(sm, v_ego),
                                                                cam_k_signed=cam_ks[sel], k_now_signed=k_now_s))
        except Exception:
          cloudlog.exception("turn speed failed")
      except Exception:
        cloudlog.exception("map_curve failed; using stock")
        self.map_curve = None

    # Speed Limit Resolver
    self.resolver.update(v_ego, sm)

    # Speed Limit Assist
    has_speed_limit = self.resolver.speed_limit_valid or self.resolver.speed_limit_last_valid
    self.sla.update(long_enabled, long_override, v_ego, a_ego, v_cruise_cluster, self.resolver.speed_limit,
                    self.resolver.speed_limit_final_last, has_speed_limit, self.resolver.distance, self.events_sp)

    sla_v, sla_a = self.sla.output_v_target, self.sla.output_a_target
    if self.limit_speed is not None:  # LOCAL PATCH (sickopilot): your own speed for each posted limit (flag limit_speed)
      try:
        r = self.resolver
        lim = r.speed_limit if (r.speed_limit_valid and r.speed_limit > 0) else (r.speed_limit_last if r.speed_limit_last_valid else 0.0)
        ls_v = self.limit_speed.update(float(lim), v_ego, bool(long_enabled and not long_override), time.monotonic(),
                                       float(r.ahead_limit), float(r.ahead_dist))
        if ls_v < sla_v:
          sla_v, sla_a = ls_v, a_ego
      except Exception:
        cloudlog.exception("limit_speed failed")
        self.limit_speed = None

    targets = {
      LongitudinalPlanSource.cruise: (v_cruise, a_ego),
      LongitudinalPlanSource.sccVision: (vision_v, vision_a),
      LongitudinalPlanSource.sccMap: (map_v, map_a),
      LongitudinalPlanSource.speedLimitAssist: (sla_v, sla_a),
    }

    self.source = min(targets, key=lambda k: targets[k][0])
    self.output_v_target, self.output_a_target = targets[self.source]
    # LOCAL PATCH (sickopilot, 2026-12-10, Matt: jerky following, "systems fighting" over the gap): the chosen target's
    # acceleration replaces the MPC's starting acceleration every cycle. Curve speed (map_curve holding / speeding up
    # after a bend) kept seeding 0..+0.6 while a car was close ahead, so the MPC's braking for it was diluted (replay of
    # drive d0: about 0 at a 20 m gap at 40 mph where stock asks -0.25) and the two reset each other. With a car within
    # following range a target may only seed MORE braking than the MPC's own state, never less.
    lead = sm['radarState'].leadOne
    v_now = sm['carState'].vEgo
    if lead.status and lead.dRel < max(LEAD_SEED_MIN_M, LEAD_SEED_T * v_now) and self.output_a_target > a_ego:
      self.output_a_target = a_ego
    return self.output_v_target, self.output_a_target

  def _map_curve_log(self, v_ego):
    mc = self.map_curve
    now = time.monotonic()
    if mc.enabled and now - getattr(self, "_mc_last_log", 0.0) > 1.0:
      self._mc_last_log = now
      cloudlog.event("map_curve", why=mc.why, map_ok=mc.map_ok, recorded=mc.recorded, with_stock=mc.with_stock,
                     active=mc.active, v=round(v_ego, 2),
                     v_target=round(min(mc.output_v_target, 99), 2), a_cmd=round(mc.a_cmd, 2),
                     lim=getattr(mc, "limiter", ""), lims={k: round(v, 2) for k, v in getattr(mc, "lim_dbg", {}).items()})

  def update(self, sm: messaging.SubMaster) -> None:
    self.events_sp.clear()
    self.dec.update(sm)
    self.e2e_alerts_helper.update(sm, self.events_sp)

  def publish_longitudinal_plan_sp(self, sm: messaging.SubMaster, pm: messaging.PubMaster) -> None:
    plan_sp_send = messaging.new_message('longitudinalPlanSP')

    plan_sp_send.valid = sm.all_checks(service_list=['carState', 'controlsState'])

    longitudinalPlanSP = plan_sp_send.longitudinalPlanSP
    longitudinalPlanSP.longitudinalPlanSource = self.source
    longitudinalPlanSP.vTarget = float(self.output_v_target)
    longitudinalPlanSP.aTarget = float(self.output_a_target)
    longitudinalPlanSP.events = self.events_sp.to_msg()

    # Dynamic Experimental Control
    dec = longitudinalPlanSP.dec
    dec.state = DecState.blended if self.dec.mode() == 'blended' else DecState.acc
    dec.enabled = self.dec.enabled()
    dec.active = self.dec.active()

    # Smart Cruise Control
    smartCruiseControl = longitudinalPlanSP.smartCruiseControl
    # Vision Control
    sccVision = smartCruiseControl.vision
    sccVision.state = self.scc.vision.state
    sccVision.vTarget = float(self.scc.vision.output_v_target)
    if self.curve is not None and self.curve.overrides_stock():  # LOCAL PATCH: report the learned controller instead
      sccVision.state = VisionState.turning if self.curve.active else VisionState.enabled
      sccVision.vTarget = float(self.curve.output_v_target)
    sccVision.aTarget = float(self.scc.vision.output_a_target)
    sccVision.currentLateralAccel = float(self.scc.vision.current_lat_acc)
    sccVision.maxPredictedLateralAccel = float(self.scc.vision.max_pred_lat_acc)
    sccVision.enabled = self.scc.vision.is_enabled
    sccVision.active = self.scc.vision.is_active
    # Map Control
    sccMap = smartCruiseControl.map
    sccMap.state = self.scc.map.state
    sccMap.vTarget = float(self.scc.map.output_v_target)
    sccMap.aTarget = float(self.scc.map.output_a_target)
    sccMap.enabled = self.scc.map.is_enabled
    sccMap.active = self.scc.map.is_active

    # Speed Limit
    speedLimit = longitudinalPlanSP.speedLimit
    resolver = speedLimit.resolver
    resolver.speedLimit = float(self.resolver.speed_limit)
    resolver.speedLimitLast = float(self.resolver.speed_limit_last)
    resolver.speedLimitFinal = float(self.resolver.speed_limit_final)
    resolver.speedLimitFinalLast = float(self.resolver.speed_limit_final_last)
    resolver.speedLimitValid = self.resolver.speed_limit_valid
    resolver.speedLimitLastValid = self.resolver.speed_limit_last_valid
    resolver.speedLimitOffset = float(self.resolver.speed_limit_offset)
    resolver.distToSpeedLimit = float(self.resolver.distance)
    resolver.source = self.resolver.source
    assist = speedLimit.assist
    assist.state = self.sla.state
    assist.enabled = self.sla.is_enabled
    assist.active = self.sla.is_active
    assist.vTarget = float(self.sla.output_v_target)
    assist.aTarget = float(self.sla.output_a_target)

    # E2E Alerts
    e2eAlerts = longitudinalPlanSP.e2eAlerts
    e2eAlerts.greenLightAlert = self.e2e_alerts_helper.green_light_alert
    e2eAlerts.leadDepartAlert = self.e2e_alerts_helper.lead_depart_alert

    pm.send('longitudinalPlanSP', plan_sp_send)
