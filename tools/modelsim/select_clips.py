"""pick a balanced clip set from scenarios.json -> clips.json (N per type, <= 2 per drive per type, V11 drives weighted)"""
import json, sys
from collections import defaultdict
N = int(sys.argv[1]) if len(sys.argv) > 1 else 6
ev = json.load(open("/data/modelsim/scenarios.json"))
logged_model = {}
for l in open("/data/modelsim/logged_models.txt"):
  k, v = l.split(); logged_model[k] = v
by = defaultdict(list)
for e in ev:
  e["logged_model"] = logged_model.get(e["route"][6:8], "?")
  by[e["kind"]].append(e)
clips = []
for kind, es in by.items():
  es.sort(key=lambda e: (e["logged_model"] == "WMIV11", e["score"]), reverse=True)
  per, taken = defaultdict(int), []
  for e in es:
    if len(taken) >= (99 if kind == "flag" else N):
      break
    gap, cap = (10, 99) if kind == "flag" else (30, 2)   # every flag counts
    if per[e["route"]] >= cap or any(e["route"] == x["route"] and abs(e["t"] - x["t"]) < gap for x in taken):
      continue
    per[e["route"]] += 1; taken.append(e)
  clips += taken
for i, c in enumerate(clips):
  c["id"] = f"{c['kind']}_{i:03d}"
json.dump(clips, open("/data/modelsim/clips.json", "w"), indent=0)
segs = sorted({(c["route"], s) for c in clips for s in range(c["seg0"], c["seg1"] + 1)})
open("/data/modelsim/clip_segments.txt", "w").write("".join(f"{r} {s}\n" for r, s in segs))
from collections import Counter
print(len(clips), "clips", dict(Counter(c["kind"] for c in clips)), "| logged model:", dict(Counter(c["logged_model"] for c in clips)),
      "|", len(segs), "video segments")
