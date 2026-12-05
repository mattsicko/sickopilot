#!/usr/bin/env python3
"""
sickopilot model simulator (runs on simlab, CPU): replays recorded camera video through any gen-12 driving model (ONNX
vision + policy pair) exactly the way the comma's modeld_v2 feeds it, and records what the model sees and wants to do.

  modelsim.py <MODEL|MODEL,MODEL,...|all> <route> <seg_from> <seg_to> [--out DIR]

Inputs per segment (simlab): /data/logs/<route>--<seg>/rlog.zst (calibration, speed, frame index, logged model) and
/data/modelsim/video/<route>--<seg>/{fcamera,ecamera}.hevc. Models: /data/modelsim/models/<MODEL>/driving_{vision,policy}.onnx.

What matches the comma (sunnypilot modeld_v2 + tinygrad split runner):
  - frames: road (fcam) -> 'img', wide (ecam) -> 'big_img'; each warped with the live calibration (get_warp_matrix),
    bilinear warpPerspective (transform.cl), packed 6x128x256 (loadyuv.cl: 4 subsampled Y planes + U + V), and the model
    gets [frame t-4, frame t] (5-frame ring at 20 Hz, i.e. now and 0.2 s ago)
  - policy state: 100-step (5 s) feature / desire history sampled every 4th step, desire as a rising-edge pulse,
    prev_desired_curv zeroed for gen >= 11 (mlsim); the POLICY RUNS BEFORE VISION each step (it sees features up to t-1),
    as sunnypilot's split runner does
  - action: get_curvature_from_plan / get_accel_from_plan with the logged lateral delay and the car's long actuator
    delay, bundle smoothing overrides
Not simulated: the car reacting to the model (open loop: every model sees the drive as it actually happened).

Output: one .npz per model with per-frame arrays (see FIELDS) + the logged model's outputs for the same frames.
"""
import argparse, json, os, sys, time
import numpy as np

sys.path.insert(0, "/opt/sp")
import av   # noqa: E402
import cv2  # noqa: E402
import onnxruntime as ort  # noqa: E402
import pickle, codecs  # noqa: E402,E401
try:   # simlab: the openpilot tree (logs, calibration, the comma's own parser)
  from openpilot.tools.lib.logreader import LogReader  # noqa: E402
  from openpilot.common.transformations.camera import DEVICE_CAMERAS  # noqa: E402
  from openpilot.common.transformations.model import get_warp_matrix  # noqa: E402
  from openpilot.sunnypilot.modeld_v2.parse_model_outputs_split import Parser  # noqa: E402
  from openpilot.sunnypilot.modeld_v2.constants import ModelConstants, Plan, Meta  # noqa: E402
  from openpilot.selfdrive.controls.lib.drive_helpers import get_accel_from_plan, get_curvature_from_plan, smooth_value  # noqa: E402
  HAVE_OP = True
except ImportError:   # GPU box: model inference only, with vendored copies of the same parser/constants/helpers
  sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "vendor"))
  from parse_model_outputs_split import Parser  # noqa: E402
  from constants import ModelConstants, Plan, Meta  # noqa: E402
  from drive_helpers import get_accel_from_plan, get_curvature_from_plan, smooth_value  # noqa: E402
  HAVE_OP = False

ROOT = os.getenv("MODELSIM_ROOT", "/data/modelsim")
MW, MH = 512, 256
DT = 0.05
T_IDXS = np.array(ModelConstants.T_IDXS)
X_IDXS = np.array(ModelConstants.X_IDXS)


# ---------------------------------------------------------------- frames
def scale_uv(M, s=0.5):
  t_out = np.array([[1 / s, 0, 0.5], [0, 1 / s, 0.5], [0, 0, 1]], dtype=np.float64)
  t_in = np.array([[s, 0, -0.5 * s], [0, s, -0.5 * s], [0, 0, 1]], dtype=np.float64)
  return t_in @ M @ t_out


def prep_frame(y, u, v, M):
  """camera YUV420 planes + model_from_camera warp -> 6x128x256 uint8 (loadyuv layout)"""
  M = M.astype(np.float64)
  fl = cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP
  Y = cv2.warpPerspective(y, M, (MW, MH), flags=fl, borderMode=cv2.BORDER_REPLICATE)
  Muv = scale_uv(M)
  U = cv2.warpPerspective(u, Muv, (MW // 2, MH // 2), flags=fl, borderMode=cv2.BORDER_REPLICATE)
  V = cv2.warpPerspective(v, Muv, (MW // 2, MH // 2), flags=fl, borderMode=cv2.BORDER_REPLICATE)
  return np.stack([Y[0::2, 0::2], Y[1::2, 0::2], Y[0::2, 1::2], Y[1::2, 1::2], U, V])


def planes(f):
  a = f.to_ndarray(format="yuv420p")
  h = f.height
  y = a[:h]; uv = a[h:].reshape(2, h // 2, f.width // 2)
  return np.ascontiguousarray(y), np.ascontiguousarray(uv[0]), np.ascontiguousarray(uv[1])


def decode(path):
  """whole file -> list of planes (~4 GB per camera-minute in memory: tests only; the runs use Stream)"""
  with av.open(path, format="hevc") as c:
    return [planes(f) for f in c.decode(video=0)]


class Stream:
  """frames of a hevc file decoded on demand, in order; get(i) -> planes of frame i (i never goes backwards).
  Frames before the clip window are decoded but not converted, so memory stays at a few frames."""
  def __init__(self, path):
    self.c = av.open(path, format="hevc"); self.it = self.c.decode(video=0); self.i = -1; self.f = None

  def get(self, i):
    while self.i < i:
      try:
        self.f = next(self.it); self.i += 1
      except StopIteration:
        return None
    return planes(self.f) if self.i == i else None

  def close(self):
    self.c.close()


# ---------------------------------------------------------------- log
def read_log(path):
  """per segment: encode index -> frameId for road/wide, calibration over time, car state, logged model by frameId"""
  d = dict(road={}, wide={}, calib=[], cs=[], model={}, lat_delay=[], device=None, sensor=None, long_delay=None, rhd=False,
           truth=[], _yaw=0.0, _lat=0.0, _long=0.0, _lead=(0.0, 0.0, 0.0, 0.0))
  for m in LogReader(path, sort_by_time=True):
    w = m.which(); t = m.logMonoTime * 1e-9
    if w == "roadEncodeIdx":
      e = m.roadEncodeIdx; d["road"][e.segmentId] = (e.frameId, e.timestampSof * 1e-9)
    elif w == "wideRoadEncodeIdx":
      e = m.wideRoadEncodeIdx; d["wide"][e.segmentId] = (e.frameId, e.timestampSof * 1e-9)
    elif w == "liveCalibration" and len(m.liveCalibration.rpyCalib) == 3:
      d["calib"].append((t, list(m.liveCalibration.rpyCalib)))
    elif w == "carState":
      cs = m.carState; d["cs"].append((t, cs.vEgo, cs.aEgo, cs.leftBlinker, cs.rightBlinker))
      d["truth"].append((t, cs.vEgo, cs.aEgo, d["_yaw"], float(cs.steeringPressed), float(cs.gasPressed), float(cs.brakePressed),
                         d["_lat"], d["_long"], *d["_lead"]))
    elif w == "livePose":
      d["_yaw"] = m.livePose.angularVelocityDevice.z
    elif w == "carControl":
      d["_lat"], d["_long"] = float(m.carControl.latActive), float(m.carControl.longActive)
    elif w == "radarState":
      l = m.radarState.leadOne; d["_lead"] = (float(l.status), l.dRel, l.vRel, l.aLeadK)
    elif w == "liveDelay":
      d["lat_delay"].append(m.liveDelay.lateralDelay)
    elif w == "deviceState" and d["device"] is None:
      d["device"] = str(m.deviceState.deviceType)
    elif w == "roadCameraState" and d["sensor"] is None:
      d["sensor"] = str(m.roadCameraState.sensor)
    elif w == "carParams" and d["long_delay"] is None:
      d["long_delay"] = m.carParams.longitudinalActuatorDelay
    elif w == "driverMonitoringState":
      d["rhd"] = m.driverMonitoringState.isRHD
    elif w == "modelV2":
      md = m.modelV2
      lead = md.leadsV3[0] if len(md.leadsV3) else None
      d["model"][md.frameId] = dict(
        curv=md.action.desiredCurvature, accel=md.action.desiredAcceleration,
        lane_probs=list(md.laneLineProbs), lead_prob=lead.prob if lead else 0.0, lead_x=lead.x[0] if lead and len(lead.x) else 0.0,
        path_y=np.interp([10.0, 20.0, 40.0], md.position.x, md.position.y) if len(md.position.x) else [0, 0, 0],
        lanes={**{f"ll{int(x)}": float(np.interp(x, md.laneLines[1].x, md.laneLines[1].y)) for x in (10.0, 20.0, 30.0)},
               **{f"lr{int(x)}": float(np.interp(x, md.laneLines[2].x, md.laneLines[2].y)) for x in (10.0, 20.0, 30.0)},
               **{f"pth{int(x)}": float(np.interp(x, md.position.x, md.position.y)) for x in (10.0, 20.0, 30.0)}}
        if len(md.laneLines) == 4 and len(md.position.x) else {},
        plan_v=np.interp([1.0, 2.0, 4.0], md.velocity.t, md.velocity.x) if len(md.velocity.x) else [0, 0, 0])
  return d


# ---------------------------------------------------------------- model
def slices(sess):
  meta = sess.get_modelmeta().custom_metadata_map
  return pickle.loads(codecs.decode(meta["output_slices"].encode(), "base64"))


class Model:
  def __init__(self, short, threads=4, providers=None):
    d = f"{ROOT}/models/{short}"
    providers = providers or ["CPUExecutionProvider"]
    if any((p[0] if isinstance(p, tuple) else p) == "CUDAExecutionProvider" for p in providers) and hasattr(ort, "preload_dlls"):
      ort.preload_dlls()   # pip-installed CUDA/cuDNN live in site-packages/nvidia/*/lib, not on the loader path
    self.short = short
    self.bundle = json.load(open(f"{d}/bundle.json"))
    so = ort.SessionOptions(); so.intra_op_num_threads = threads; so.inter_op_num_threads = 1
    so.add_session_config_entry("session.intra_op.allow_spinning", "0")   # many sessions per process: no busy-waiting
    self.vis = ort.InferenceSession(f"{d}/driving_vision.onnx", so, providers=providers)
    self.pol = ort.InferenceSession(f"{d}/driving_policy.onnx", so, providers=providers)
    self.vis_slices, self.pol_slices = slices(self.vis), slices(self.pol)
    # identical vision networks (many community models only retrain the policy): run once per frame, share the output
    import hashlib
    with open(f"{d}/driving_vision.onnx", "rb") as f:
      self.vis_key = hashlib.sha256(f.read()).hexdigest()
    self.parser = Parser()
    self.shapes = {i.name: i.shape for i in self.pol.get_inputs()}
    self.gen = int(self.bundle.get("generation", 12))
    ov = self.bundle.get("overrides", {})
    self.lat_smooth, self.long_smooth = float(ov.get("lat", ".0")), float(ov.get("long", ".0"))
    self.desire_key = next(k for k in self.shapes if k.startswith("desire"))
    self.reset()

  def reset(self):
    self.inputs = {k: np.zeros(s, dtype=np.float32) for k, s in self.shapes.items()}
    self.tbuf, self.tidx = {}, {}
    for k, s in self.shapes.items():   # same rules as sunnypilot ModelState for split models (history 25)
      if len(s) == 3 and s[1] > 1:
        hist = s[1] * 4 if s[1] < 99 else s[1]
        skip = hist // s[1]
        self.tidx[k] = np.arange(hist)[-1 - (skip * (s[1] - 1))::skip]
        self.tbuf[k] = np.zeros((1, hist, s[2]), dtype=np.float32)
    self.prev_desire = np.zeros(self.shapes[self.desire_key][2], dtype=np.float32)
    self.prev_curv = 0.0; self.prev_accel = 0.0

  def step(self, img, big_img, desire_vec, rhd, v_ego, lat_delay, vis_cache=None):
    dk = self.desire_key
    new = np.where(desire_vec - self.prev_desire > .99, desire_vec, 0); new[0] = 0
    self.prev_desire[:] = desire_vec
    self.tbuf[dk][0, :-1] = self.tbuf[dk][0, 1:]; self.tbuf[dk][0, -1] = new
    s = self.shapes[dk]; skip = self.tbuf[dk].shape[1] // s[1]
    self.inputs[dk][:] = self.tbuf[dk][0].reshape(s[0], s[1], skip, -1).max(axis=2)
    tc = np.zeros(2, dtype=np.float32); tc[int(rhd)] = 1
    self.inputs["traffic_convention"][:] = tc
    if "lateral_control_params" in self.inputs:
      self.inputs["lateral_control_params"][:] = [v_ego, lat_delay + self.lat_smooth]
    # policy first (features up to t-1), then vision - as the comma's split runner
    pol_raw = self.pol.run(None, {k: v.astype(np.float16) for k, v in self.inputs.items()})[0].flatten()
    if vis_cache is not None and self.vis_key in vis_cache:
      vis_raw = vis_cache[self.vis_key].copy()   # the parser works in place on some outputs
    else:
      vis_raw = self.vis.run(None, {"img": img[None], "big_img": big_img[None]})[0].flatten()
      if vis_cache is not None:
        vis_cache[self.vis_key] = vis_raw.copy()
    out = {**self.parser.parse_policy_outputs({k: pol_raw[np.newaxis, v] for k, v in self.pol_slices.items()}),
           **self.parser.parse_vision_outputs({k: vis_raw[np.newaxis, v] for k, v in self.vis_slices.items()})}
    fb = self.tbuf["features_buffer"]; fb[0, :-1] = fb[0, 1:]; fb[0, -1] = out["hidden_state"][0, :]
    self.inputs["features_buffer"][:] = fb[0, self.tidx["features_buffer"]]
    for k in ("prev_desired_curvs", "prev_desired_curv"):
      if k in self.tbuf and "desired_curvature" in out:
        b = self.tbuf[k]; b[0, :-1] = b[0, 1:]; b[0, -1, :] = out["desired_curvature"][0, :]
        self.inputs[k][:] = 0 if self.gen >= 11 else b[0, self.tidx[k]]
    return out

  def action(self, out, v_ego, lat_delay, long_delay):
    plan = out["plan"][0]
    if "planplus" in out:
      plan = plan + out["planplus"][0]
    accel, stop = get_accel_from_plan(plan[:, Plan.VELOCITY][:, 0], plan[:, Plan.ACCELERATION][:, 0], T_IDXS,
                                      action_t=long_delay + self.long_smooth + DT)
    accel = smooth_value(accel, self.prev_accel, self.long_smooth)
    curv = float(get_curvature_from_plan(plan[:, Plan.T_FROM_CURRENT_EULER][:, 2], plan[:, Plan.ORIENTATION_RATE][:, 2],
                                         T_IDXS, v_ego, lat_delay + self.lat_smooth + DT))
    if v_ego > 0.3:
      curv = smooth_value(curv, self.prev_curv, self.lat_smooth)
    else:
      curv = self.prev_curv
    self.prev_curv, self.prev_accel = curv, accel
    return curv, float(accel), bool(stop), plan


LANE_X = (10.0, 20.0, 30.0)
LANE_FIELDS = [f"{k}{int(x)}" for x in LANE_X for k in ("ll", "lr", "pth")]
FIELDS = LANE_FIELDS + ["t", "frame_id", "v_ego", "a_ego", "curv", "accel", "stop", "plan_v1", "plan_v2", "plan_v4", "plan_a1",
          "path_y10", "path_y20", "path_y40", "lane_p0", "lane_p1", "lane_p2", "lane_p3", "lane_y_l", "lane_y_r",
          "edge_y_l", "edge_y_r", "lead_p", "lead_x", "lead_v", "lead_a", "brake3", "brake4", "brake5", "gas_press",
          "brake_press", "steer_press", "engaged"]


def record(out, curv, accel, stop, plan, t, fid, v, a):
  pos = plan[:, Plan.POSITION]
  py = np.interp([10.0, 20.0, 40.0], pos[:, 0], pos[:, 1])
  pv = np.interp([1.0, 2.0, 4.0], T_IDXS, plan[:, Plan.VELOCITY][:, 0])
  pa = float(np.interp(1.0, T_IDXS, plan[:, Plan.ACCELERATION][:, 0]))
  ll = out["lane_lines"][0]          # (4 lines, 33 x, 2: y,z)
  lanes = {}
  lp = out["lane_lines_prob"][0][1::2] if out["lane_lines_prob"].shape[-1] == 8 else out["lane_lines_prob"][0]
  re = out["road_edges"][0]
  xi = int(np.searchsorted(X_IDXS, 15.0))
  lead = out["lead"][0]              # (hypotheses/times, ...) -> use the first lead, t=0
  lead0 = lead[0] if lead.ndim == 3 else lead
  meta = out["meta"][0]
  for x in LANE_X:   # ego lane: lane line 1 = left of the car, 2 = right; planned path at the same distance ahead
    r_ = {f"ll{int(x)}": float(np.interp(x, X_IDXS, ll[1, :, 0])), f"lr{int(x)}": float(np.interp(x, X_IDXS, ll[2, :, 0])),
          f"pth{int(x)}": float(np.interp(x, pos[:, 0], pos[:, 1]))}
    lanes.update(r_)
  r = dict(t=t, frame_id=fid, v_ego=v, a_ego=a, curv=curv, accel=accel, stop=stop, plan_v1=pv[0], plan_v2=pv[1], plan_v4=pv[2],
           plan_a1=pa, path_y10=py[0], path_y20=py[1], path_y40=py[2], lane_p0=lp[0], lane_p1=lp[1], lane_p2=lp[2],
           lane_p3=lp[3], lane_y_l=ll[1, xi, 0], lane_y_r=ll[2, xi, 0], edge_y_l=re[0, xi, 0], edge_y_r=re[1, xi, 0],
           lead_p=float(out["lead_prob"][0][0]), lead_x=float(lead0[0, 0]), lead_v=float(lead0[0, 2]), lead_a=float(lead0[0, 3]),
           brake3=0.0, brake4=0.0, brake5=0.0, gas_press=0.0, brake_press=0.0, steer_press=0.0, engaged=float(meta[0]))
  r.update(lanes)
  try:   # meta layout (sunnypilot constants): engaged, then disengage probs per horizon, then brake probs
    r.update(gas_press=float(meta[Meta.GAS_DISENGAGE][0]), brake_press=float(meta[Meta.BRAKE_DISENGAGE][0]),
             steer_press=float(meta[Meta.STEER_OVERRIDE][0]), brake3=float(meta[Meta.HARD_BRAKE_3][0]),
             brake4=float(meta[Meta.HARD_BRAKE_4][0]), brake5=float(meta[Meta.HARD_BRAKE_5][0]))
  except Exception:
    pass
  return r


# ---------------------------------------------------------------- main
TRUTH = ["t", "v", "a", "yaw", "steer", "gas", "brake", "lat_active", "long_active", "lead", "d_rel", "v_rel", "a_lead"]


JOB_COLS = ["seg", "i", "j", "fid", "tsof", "v", "a", "lat_delay", "long_delay", "rhd"]


def plan_clip(route, s0, s1, t0=None, t1=None):
  """stage 1 (simlab, needs the logs): every frame to feed - road/wide frame index, calibration warps, speed, delays -
  plus the ground truth and the logged model's outputs for the same frames"""
  rows, warps, truth, logged = [], [], [], []
  for s in range(s0, s1 + 1):
    lg = read_log(f"/data/logs/{route}--{s}/rlog.zst")
    dc = DEVICE_CAMERAS[(lg["device"] or "tici", lg["sensor"] or "ar0231")]
    long_delay = lg["long_delay"] if lg["long_delay"] is not None else 0.15
    lat_delay = float(np.median(lg["lat_delay"])) if lg["lat_delay"] else 0.4
    n_frames = max(lg["road"]) + 1 if lg["road"] else 0
    wide_by_fid = {fid: i for i, (fid, _) in lg["wide"].items()}
    cal_t = np.array([c[0] for c in lg["calib"]]) if lg["calib"] else np.zeros(1)
    cs = np.array([(c[0], c[1], c[2]) for c in lg["cs"]]) if lg["cs"] else np.zeros((1, 3))
    for i in range(n_frames):
      if i not in lg["road"]:
        continue
      fid, tsof = lg["road"][i]
      if (t0 is not None and tsof < t0) or (t1 is not None and tsof > t1):
        continue
      j = wide_by_fid.get(fid)
      if j is None:
        continue
      k = int(np.searchsorted(cal_t, tsof)) - 1 if lg["calib"] else -1   # calibration in force at this frame
      rpy = np.array(lg["calib"][max(k, 0)][1] if lg["calib"] else [0, 0, 0], dtype=np.float32)
      warps.append((get_warp_matrix(rpy, dc.fcam.intrinsics, False), get_warp_matrix(rpy, dc.ecam.intrinsics, True)))
      ci = min(int(np.searchsorted(cs[:, 0], tsof)), len(cs) - 1)
      rows.append((s, i, j, fid, tsof, float(cs[ci, 1]), float(cs[ci, 2]), lat_delay, long_delay, float(lg["rhd"])))
      lm = lg["model"].get(fid)
      if lm is not None:
        logged.append(dict(t=tsof, frame_id=fid, curv=lm["curv"], accel=lm["accel"], lead_p=lm["lead_prob"], lead_x=lm["lead_x"],
                           lane_p1=lm["lane_probs"][1] if len(lm["lane_probs"]) > 2 else 0, lane_p2=lm["lane_probs"][2] if len(lm["lane_probs"]) > 2 else 0,
                           path_y10=lm["path_y"][0], path_y20=lm["path_y"][1], path_y40=lm["path_y"][2], plan_v2=lm["plan_v"][1],
                           **{k: lm["lanes"].get(k, np.nan) for k in LANE_FIELDS}))
    truth += [x for x in lg["truth"] if (t0 is None or x[0] >= t0 - 1) and (t1 is None or x[0] <= t1 + 5)]
  job = {k: np.array([r[n] for r in rows]) for n, k in enumerate(JOB_COLS)}
  job["Mr"] = np.array([w[0] for w in warps], dtype=np.float64).reshape(-1, 3, 3)
  job["Mw"] = np.array([w[1] for w in warps], dtype=np.float64).reshape(-1, 3, 3)
  return job, truth, logged


def save_plan(job, truth, logged, route, out_dir, tag, job_dir=None):
  os.makedirs(out_dir, exist_ok=True)
  if truth:
    np.savez_compressed(f"{out_dir}/{tag}_TRUTH.npz", **{k: np.array([x[i] for x in truth]) for i, k in enumerate(TRUTH)})
  if logged:
    np.savez_compressed(f"{out_dir}/{tag}_LOGGED.npz", **{k: np.array([x[k] for x in logged]) for k in logged[0]})
  if job_dir:
    os.makedirs(job_dir, exist_ok=True)
    np.savez_compressed(f"{job_dir}/{tag}.npz", route=np.array(route), **job)


def infer(models, job, route, video_root, out_dir, tag):
  """stage 2 (simlab CPU or the GPU box): decode the video, warp, run every model frame by frame, save one file per model"""
  for m in models:
    m.reset()
  rows = {m.short: [] for m in models}
  ring = {"img": [], "big_img": []}
  segs = job["seg"].astype(int)
  for s in sorted(set(segs.tolist())):
    tseg = time.time()
    fc = Stream(f"{video_root}/{route}--{s}/fcamera.hevc")
    ec = Stream(f"{video_root}/{route}--{s}/ecamera.hevc")
    for n in np.flatnonzero(segs == s):
      pr, pw = fc.get(int(job["i"][n])), ec.get(int(job["j"][n]))
      if pr is None or pw is None:
        continue
      fr, fw = prep_frame(*pr, job["Mr"][n]), prep_frame(*pw, job["Mw"][n])
      for name, f in (("img", fr), ("big_img", fw)):
        ring[name].append(f)
        if len(ring[name]) > 5:
          ring[name].pop(0)
      if len(ring["img"]) < 5:
        continue
      img = np.concatenate([ring["img"][0], ring["img"][-1]])
      big = np.concatenate([ring["big_img"][0], ring["big_img"][-1]])
      v, a = float(job["v"][n]), float(job["a"][n])
      lat_delay, long_delay = float(job["lat_delay"][n]), float(job["long_delay"][n])
      desire = np.zeros(8, dtype=np.float32)    # no lane change / turn requests during replay
      vis_cache = {}
      for m in models:
        out = m.step(img, big, desire, bool(job["rhd"][n]), v, lat_delay, vis_cache)
        curv, accel, stop, plan = m.action(out, v, lat_delay, long_delay)
        rows[m.short].append(record(out, curv, accel, stop, plan, float(job["tsof"][n]), int(job["fid"][n]), v, a))
    fc.close(); ec.close()
    print(f"{route} seg {s}: {int((segs == s).sum())} frames, {len(models)} models, {time.time() - tseg:.0f} s", flush=True)
  os.makedirs(out_dir, exist_ok=True)
  for m in models:
    r = rows[m.short]
    np.savez_compressed(f"{out_dir}/{tag}_{m.short}.npz", **{k: np.array([x[k] for x in r]) for k in FIELDS})


def run(models, route, s0, s1, out_dir, t0=None, t1=None, tag=None):
  """both stages on simlab"""
  tag = tag or f"{route}_{s0}-{s1}"
  job, truth, logged = plan_clip(route, s0, s1, t0, t1)
  save_plan(job, truth, logged, route, out_dir, tag)
  infer(models, job, route, f"{ROOT}/video", out_dir, tag)
  return tag


if __name__ == "__main__":
  ap = argparse.ArgumentParser()
  ap.add_argument("models"); ap.add_argument("route"); ap.add_argument("s0", type=int); ap.add_argument("s1", type=int)
  ap.add_argument("--out", default=f"{ROOT}/out"); ap.add_argument("--threads", type=int, default=4)
  a = ap.parse_args()
  names = sorted(os.listdir(f"{ROOT}/models")) if a.models == "all" else a.models.split(",")
  ms = [Model(n, a.threads) for n in names]
  print("tag", run(ms, a.route, a.s0, a.s1, a.out))
