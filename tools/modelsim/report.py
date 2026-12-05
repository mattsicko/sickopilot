#!/usr/bin/env python3
"""metrics.json -> /data/modelsim/out/report.md: per scenario type, models ranked on the metrics that matter there."""
import json
from collections import defaultdict
import numpy as np

ROOT = "/data/modelsim"
NAMES = {}
for b in json.load(open(f"{ROOT}/models_v10.json"))["bundles"]:
  NAMES[b["short_name"]] = b["display_name"].split(" (")[0].replace("  ", " ")

# metric: (label, better: 'low' | 'high' | 'near100', format)
MET = {
  "bend_read": ("bend read %", "near100", "{:.0f}"), "path40": ("path 40 m err (m)", "low", "{:.2f}"),
  "path20": ("path 20 m err (m)", "low", "{:.2f}"), "steer_err": ("steer err (m/s2)", "low", "{:.2f}"),
  "wobble": ("jitter (m/s2)", "low", "{:.3f}"), "lead_hit": ("lead seen %", "high", "{:.0f}"),
  "lead_dist": ("lead dist err (m)", "low", "{:.1f}"), "lead_false": ("phantom lead %", "low", "{:.1f}"),
  "brake_react": ("brake reaction (s)", "low", "{:+.1f}"), "lane_conf": ("lane conf %", "high", "{:.0f}"),
  "takeover_path40": ("vs your path (m)", "low", "{:.2f}"),
  "lane_dev": ("off-centre avg (cm)", "low", "{:.0f}"), "lane_dev_p95": ("off-centre worst 5% (cm)", "low", "{:.0f}"),
  "lane_bias": ("lean (cm, + right / - left)", "near0", "{:+.0f}"), "corner_cut": ("bends (cm, + cuts / - wide)", "near0", "{:+.0f}"),
}
LANE = ["lane_dev", "lane_dev_p95", "lane_bias", "corner_cut"]
KINDS = {
  "sharp_bend": ("Sharp bends", ["bend_read", "path40", "lane_dev", "steer_err", "wobble"], 2.0),
  "s_curve": ("S-curves", ["bend_read", "path40", "lane_dev", "steer_err", "wobble"], 2.0),
  "hwy_curve": ("Highway curves", ["bend_read", "path40", "lane_dev", "steer_err", "wobble"], 1.5),
  "flag": ("Your flagged moments", ["bend_read", "path40", "lane_dev", "steer_err", "wobble"], 1.5),
  "turn": ("Intersection turns", ["path20", "steer_err"], 0.5),
  "lead_brake": ("Car ahead braking", ["brake_react", "lead_hit", "lead_dist"], 1.0),
  "cut_in": ("Cut-ins", ["lead_hit", "lead_dist"], 1.0),
  "stop_go": ("Stop and go", ["lead_hit", "lead_dist", "lead_false"], 0.5),
  "no_lines": ("Faded / no lane lines", ["lane_dev", "path40", "wobble", "lane_conf"], 1.0),
  "night": ("Night", ["lane_dev", "path40", "wobble", "lead_hit", "lead_false"], 1.0),
  "takeover": ("Where you took over", ["takeover_path40", "path40"], 1.0),
}


def badness(metric, x):
  better = MET[metric][1]
  return -x if better == "high" else (abs(x - 100) if better == "near100" else (abs(x) if better == "near0" else x))


def main():
  rows = json.load(open(f"{ROOT}/out/metrics.json"))
  by = defaultdict(lambda: defaultdict(list))   # kind -> model -> rows
  for r in rows:
    if r["model"] != "CAR (as driven)":
      by[r["kind"]][r["model"]].append(r)
  car = defaultdict(list)   # the car's actual line: shown in the lane tables, never ranked
  for r in rows:
    if r["model"] == "CAR (as driven)":
      car[r["kind"]].append(r)
  lines = ["# Driving model comparison (sickopilot modelsim)", "",
           "Same recorded video fed to every model, exactly as the comma prepares it. `*` = the model that was actually "
           "driving on those clips (its own logged output; it was steering, so it has a home advantage on path metrics).",
           "Rank = average rank over the metrics of that scenario (1 = best).", ""]
  overall = defaultdict(list)
  for kind, (title, mets, weight) in KINDS.items():
    models = by.get(kind)
    if not models:
      continue
    agg = {}
    for m, rs in models.items():
      agg[m] = {k: (float(np.median([r[k] for r in rs if r.get(k) is not None])) if any(r.get(k) is not None for r in rs) else None) for k in mets}
      agg[m]["n"] = len(rs)
    ranks = defaultdict(list)
    for k in mets:
      vals = sorted((badness(k, a[k]), m) for m, a in agg.items() if a[k] is not None)
      for i, (_, m) in enumerate(vals):
        ranks[m].append(i + 1)
    avg = {m: float(np.mean(r)) for m, r in ranks.items() if r}
    order = sorted(avg, key=avg.get)
    n_clips = len({r["clip"] for rs in models.values() for r in rs})
    lines += [f"## {title} ({n_clips} clips)", "", "| rank | model | " + " | ".join(MET[k][0] for k in mets) + " |",
              "|---|---|" + "---|" * len(mets)]
    for i, m in enumerate(order):
      cells = [(MET[k][2].format(agg[m][k]) if agg[m][k] is not None else "-") for k in mets]
      lines.append(f"| {i + 1} | {NAMES.get(m.rstrip('*'), m.rstrip('*'))}{'*' if m.endswith('*') else ''} | " + " | ".join(cells) + " |")
      if not m.endswith("*"):
        overall[m].append((avg[m], weight, len(order)))
    lines.append("")
    # lane position: every model + the car's actual line, same lane-centre reference
    lagg = {}
    for m, rs in list(models.items()) + [("CAR (as driven)", car.get(kind, []))]:
      vals = {k: [r[k] for r in rs if r.get(k) is not None] for k in LANE}
      if vals["lane_dev"]:
        lagg[m] = {k: (float(np.median(v)) if v else None) for k, v in vals.items()}   # median over clips
    if lagg:
      wd = [r.get("lane_width") for rs in models.values() for r in rs if r.get("lane_width")]
      lines += [f"Lane position ({title.lower()}; lane width ~{np.median(wd):.1f} m):" if wd else "Lane position:", "",
                "| model | " + " | ".join(MET[k][0] for k in LANE) + " |", "|---|" + "---|" * len(LANE)]
      for m in sorted(lagg, key=lambda m: (m == "CAR (as driven)", lagg[m]["lane_dev"])):
        nm = m if m == "CAR (as driven)" else f"{NAMES.get(m.rstrip('*'), m.rstrip('*'))}{'*' if m.endswith('*') else ''}"
        lines.append(f"| {nm} | " + " | ".join(MET[k][2].format(lagg[m][k]) if lagg[m][k] is not None else "-" for k in LANE) + " |")
      lines.append("")
  # overall: weighted mean of per-scenario average ranks
  tot = {m: sum(a * w for a, w, _ in v) / sum(w for _, w, _ in v) for m, v in overall.items()}
  lines += ["## Overall (bends weighted double)", "", "| rank | model | weighted avg rank |", "|---|---|---|"]
  for i, m in enumerate(sorted(tot, key=tot.get)):
    lines.append(f"| {i + 1} | {NAMES.get(m, m)} | {tot[m]:.1f} |")
  open(f"{ROOT}/out/report.md", "w").write("\n".join(lines) + "\n")
  print("\n".join(lines))


if __name__ == "__main__":
  main()
