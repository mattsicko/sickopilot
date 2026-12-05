#!/usr/bin/env python3
"""
Score every model on every replayed clip against what really happened (gyro/speed path, radar lead, your inputs).
  metrics.py  -> /data/modelsim/out/metrics.json (one row per clip x model) + prints a short summary

Window scored: from 5 s into the clip (model memory warmed up) to the end. Metrics (lower is better unless noted):
  path20 / path40   m    where the model expected the car 20 / 40 m ahead vs where it actually went (median)
  bend_read         %    bends (|actual offset 40 m ahead| > 2 m) in the 3 s before the peak: model offset / actual (100 ideal)
  steer_err         m/s2 desired curvature vs the curvature actually driven 0.4 s later, as lateral accel (median)
  wobble            m/s2 frame-to-frame jitter of the desired curvature (as lateral accel, std)
  lead_hit          %    frames with a radar lead < 80 m where the model also sees a lead (higher better)
  lead_dist         m    model lead distance vs radar (median, when both see it)
  lead_false        %    frames the model sees a lead < 60 m but the radar has none
  brake_react       s    lead braking clips: radar lead starts braking -> model asks for <= -1 m/s2 (None if never)
  lane_conf         %    min(left, right) lane-line confidence (mean; higher = surer of the lines)
  takeover_path40   m    takeover clips: path40 error from the moment you took over (the path you chose)
"""
import glob, json, os
import numpy as np

ROOT = "/data/modelsim"; OUT = f"{ROOT}/out/clips"
WARM = 5.0


def future_path(tr, t_q, horizon=4.0):
  """actual path from each query time: y offset when the car had travelled 20 / 40 m (vehicle frame at t_q)"""
  t, v, yaw = tr["t"], tr["v"], tr["yaw"]
  dt = np.diff(t, prepend=t[0]).clip(0, 0.2)
  y20, y40 = np.full(len(t_q), np.nan), np.full(len(t_q), np.nan)
  for n, tq in enumerate(t_q):
    m = (t >= tq) & (t <= tq + horizon)
    if m.sum() < 10:
      continue
    psi = np.cumsum(yaw[m] * dt[m]); x = np.cumsum(v[m] * np.cos(psi) * dt[m]); y = np.cumsum(v[m] * np.sin(psi) * dt[m])
    if x[-1] >= 20: y20[n] = np.interp(20, x, y)
    if x[-1] >= 40: y40[n] = np.interp(40, x, y)
  return y20, y40


def nanmed(x):
  x = np.asarray(x, dtype=float); x = x[np.isfinite(x)]
  return float(np.median(x)) if len(x) else None


def score(clip, name, d, tr, sign, csign):
  t = d["t"]; ev = clip["t"]
  w = t >= clip["t0"] + WARM
  if w.sum() < 20:
    return None
  vq = np.interp(t, tr["t"], tr["v"])
  y20, y40 = future_path(tr, t)
  r = dict(clip=clip["id"], kind=clip["kind"], route=clip["route"], model=name, logged_model=clip.get("logged_model", "?"))
  mv = w & (vq > 5)
  r["path20"] = nanmed(np.abs(sign * d["path_y20"][mv] - y20[mv]))
  r["path40"] = nanmed(np.abs(sign * d["path_y40"][mv] - y40[mv]))
  if clip["kind"] in ("sharp_bend", "s_curve", "hwy_curve", "flag", "turn"):
    pre = mv & (t >= ev - 3.0) & (t <= ev - 0.3) & (np.abs(y40) > 2.0)
    r["bend_read"] = nanmed(100 * sign * d["path_y40"][pre] / y40[pre]) if pre.any() else None
  if "curv" in d:
    k_true = np.interp(t + 0.4, tr["t"], tr["yaw"] / np.maximum(tr["v"], 1.0))
    r["steer_err"] = nanmed(np.abs(csign * d["curv"][mv] - k_true[mv]) * vq[mv] ** 2)
    c = csign * d["curv"][w] * vq[w] ** 2
    r["wobble"] = float(np.std(np.diff(c))) if len(c) > 5 else None
  if "lead_p" in d:
    dr = np.interp(t, tr["t"], tr["d_rel"]); ld = np.interp(t, tr["t"], tr["lead"]) > 0.5
    rl = w & ld & (dr < 80); nl = w & ~ld
    if rl.sum() > 10:
      r["lead_hit"] = float(100 * np.mean(d["lead_p"][rl] > 0.5))
      both = rl & (d["lead_p"] > 0.5)
      r["lead_dist"] = nanmed(np.abs(d["lead_x"][both] - dr[both])) if both.any() else None
    if nl.sum() > 10:
      r["lead_false"] = float(100 * np.mean((d["lead_p"][nl] > 0.5) & (d["lead_x"][nl] < 60)))
  if clip["kind"] == "lead_brake" and "accel" in d:
    al = np.interp(t, tr["t"], tr["a_lead"]); ld = np.interp(t, tr["t"], tr["lead"]) > 0.5
    on = np.flatnonzero(w & ld & (al <= -1.0))
    if len(on):
      t_on = t[on[0]]; resp = np.flatnonzero((t >= t_on - 1.0) & (d["accel"] <= -1.0))
      r["brake_react"] = float(t[resp[0]] - t_on) if len(resp) else None
  if "lane_p1" in d:
    r["lane_conf"] = float(100 * np.mean(np.minimum(d["lane_p1"][w], d["lane_p2"][w])))
  if clip["kind"] == "takeover":
    tk = mv & (t >= ev) & (t <= ev + 4)
    r["takeover_path40"] = nanmed(np.abs(sign * d["path_y40"][tk] - y40[tk])) if tk.any() else None
  return r


LX = (10, 20, 30)


def lane_metrics(clip, files, tr, sign):
  """lane-centre deviation. Reference centre per frame & distance = median centre of the models that are confident of
  both lane lines (>= 0.5); needs >= 3 such models. Per model: its planned path vs that centre. Also the car's actual
  line (gyro path 20 m ahead) vs the centre. Returns {model: {...}} in cm; y sign fixed so + = right of centre."""
  data = {}
  for name, f in files.items():
    d = dict(np.load(f))
    if "pth20" not in d:
      return {}
    data[name] = d
  sims = [n for n in data if not n.endswith("*")]
  if len(sims) < 3:
    return {}
  ref = data[sims[0]]; fids = ref["frame_id"]; t = ref["t"]
  idx = {n: {f: i for i, f in enumerate(data[n]["frame_id"])} for n in data}
  common = [k for k, f in enumerate(fids) if all(f in idx[n] for n in sims)]
  if len(common) < 20:
    return {}
  rows = {n: np.array([idx[n][fids[k]] for k in common]) for n in sims}
  tt = t[common]
  w = tt >= clip["t0"] + WARM
  # which way is right: the left lane line should be on the left
  lsign = 1.0 if np.nanmedian(data[sims[0]]["ll20"]) < np.nanmedian(data[sims[0]]["lr20"]) else -1.0
  centre, width = {}, {}
  for x in LX:
    c = np.full(len(common), np.nan); wd = np.full(len(common), np.nan)
    C = np.array([(data[n][f"ll{x}"][rows[n]] + data[n][f"lr{x}"][rows[n]]) / 2 for n in sims])
    W = np.array([np.abs(data[n][f"lr{x}"][rows[n]] - data[n][f"ll{x}"][rows[n]]) for n in sims])
    conf = np.array([np.minimum(data[n]["lane_p1"][rows[n]], data[n]["lane_p2"][rows[n]]) >= 0.5 for n in sims])
    for k in range(len(common)):
      ok = conf[:, k]
      if ok.sum() >= 3:
        c[k] = np.median(C[ok, k]); wd[k] = np.median(W[ok, k])
    centre[x], width[x] = c, wd
  yaw_t = np.interp(tt, tr["t"], tr["yaw"]); v_t = np.interp(tt, tr["t"], tr["v"])
  # inside of the bend (in the + = right frame): the way the paths themselves bend 20 m ahead
  inside = np.sign(lsign * np.median(np.array([data[n]["pth20"][rows[n]] for n in sims]), axis=0))
  curving = np.abs(yaw_t * v_t) >= 1.0
  out = {}

  real_lane = np.isfinite(width[20]) & (width[20] >= 2.3) & (width[20] <= 4.5)   # not ramps / merges / turn areas

  def stats(dev_cm, name):
    m = w & np.isfinite(dev_cm) & (v_t > 5) & real_lane
    if m.sum() < 10:
      return
    o = dict(lane_dev=float(np.mean(np.abs(dev_cm[m]))), lane_dev_p95=float(np.percentile(np.abs(dev_cm[m]), 95)),
             lane_bias=float(np.mean(dev_cm[m])))
    mc = m & curving
    if mc.sum() >= 10:
      o["corner_cut"] = float(np.mean(dev_cm[mc] * inside[mc]))   # + = toward the inside (cuts), - = swings wide
    out[name] = o

  for n in sims:
    dev = lsign * (data[n]["pth20"][rows[n]] - centre[20]) * 100
    stats(dev, n)
  for n in data:
    if n.endswith("*"):   # the model that was driving (its own logged output)
      li = {f: i for i, f in enumerate(data[n]["frame_id"])}
      dev = np.array([lsign * (data[n]["pth20"][li[fids[k]]] - centre[20][j]) * 100 if fids[k] in li else np.nan
                      for j, k in enumerate(common)])
      stats(dev, n)
  # the car's actual line 20 m ahead (gyro path), same reference
  y20, _ = future_path(tr, tt)
  stats(lsign * (sign * y20 - centre[20]) * 100, "CAR (as driven)")   # gyro path in the model's frame (sign fit in main)
  out["_lane_width"] = float(np.nanmedian(width[20][w])) if np.isfinite(width[20][w]).any() else None
  return out


def main():
  clips = {c["id"]: c for c in json.load(open(f"{ROOT}/clips.json"))}
  rows = []
  # path sign convention: fit once on the logged model vs the gyro path (+1 or -1)
  s_num = c_num = 0.0
  for cid, c in clips.items():
    fl, ft = f"{OUT}/{cid}_LOGGED.npz", f"{OUT}/{cid}_TRUTH.npz"
    if os.path.exists(fl) and os.path.exists(ft):
      d, tr = dict(np.load(fl)), dict(np.load(ft)); _, y40 = future_path(tr, d["t"]); ok = np.isfinite(y40)
      s_num += float(np.sum(d["path_y40"][ok] * y40[ok]))
      k_true = np.interp(d["t"] + 0.4, tr["t"], tr["yaw"] / np.maximum(tr["v"], 1.0))
      c_num += float(np.sum(d["curv"] * k_true))
  sign = 1.0 if s_num >= 0 else -1.0
  csign = 1.0 if c_num >= 0 else -1.0
  print(f"path sign {sign:+.0f}, curvature sign {csign:+.0f}")
  for cid, c in clips.items():
    ft = f"{OUT}/{cid}_TRUTH.npz"
    if not os.path.exists(ft):
      continue
    tr = dict(np.load(ft))
    files = {}
    for f in sorted(glob.glob(f"{OUT}/{cid}_*.npz")):
      nm = f[len(f"{OUT}/{cid}_"):-4]
      if nm != "TRUTH":
        files[f"{c.get('logged_model', '?')}*" if nm == "LOGGED" else nm] = f
    files = {("unknown model (older drive)*" if k == "?*" else k): v for k, v in files.items()}
    lm = lane_metrics(c, files, tr, sign)
    for nm, o in lm.items():
      if nm == "CAR (as driven)":
        rows.append(dict(clip=cid, kind=c["kind"], route=c["route"], model=nm, logged_model=c.get("logged_model", "?"), **o))
    for f in sorted(glob.glob(f"{OUT}/{cid}_*.npz")):
      name = f[len(f"{OUT}/{cid}_"):-4]
      if name == "TRUTH":
        continue
      if name == "LOGGED":
        name = f"{c.get('logged_model', '?')}*"   # * = the model that was actually driving (its own logged output)
        if name == "?*":
          name = "unknown model (older drive)*"
      r = score(c, name, dict(np.load(f)), tr, sign, csign)
      if r:
        r.update(lm.get(name, {}))
        if lm.get("_lane_width"):
          r["lane_width"] = lm["_lane_width"]
        rows.append(r)
  json.dump(rows, open(f"{ROOT}/out/metrics.json", "w"), indent=0)
  print(f"{len(rows)} rows from {len({r['clip'] for r in rows})} clips")


if __name__ == "__main__":
  main()
