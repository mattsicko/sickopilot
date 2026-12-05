#!/usr/bin/env python3
"""run every model on every clip in clips.json (skips clips already done / without video). 3 workers x 4 threads.
  batch.py [MODELS|all] [--workers 3]   -> /data/modelsim/out/clips/<clip id>_<MODEL|LOGGED|TRUTH>.npz"""
import json, os, sys, time, traceback
from multiprocessing import Process
sys.path.insert(0, "/data/modelsim/tools")
import modelsim as ms  # noqa: E402

ROOT = "/data/modelsim"; OUT = f"{ROOT}/out/clips"


def worker(k, n, names):
  models = [ms.Model(x, 4) for x in names]
  clips = json.load(open(f"{ROOT}/clips.json"))[k::n]
  for c in clips:
    done = all(os.path.exists(f"{OUT}/{c['id']}_{m}.npz") for m in names)
    vids = all(os.path.exists(f"{ROOT}/video/{c['route']}--{s}/ecamera.hevc") for s in range(c["seg0"], c["seg1"] + 1))
    if done or not vids:
      continue
    t = time.time()
    try:
      ms.run(models, c["route"], c["seg0"], c["seg1"], OUT, t0=c["t0"], t1=c["t1"], tag=c["id"])
      print(f"[w{k}] {c['id']} done in {time.time() - t:.0f} s", flush=True)
    except Exception:
      print(f"[w{k}] {c['id']} FAILED\n{traceback.format_exc()}", flush=True)


if __name__ == "__main__":
  names = sorted(os.listdir(f"{ROOT}/models")) if len(sys.argv) < 2 or sys.argv[1] == "all" else sys.argv[1].split(",")
  n = int(sys.argv[sys.argv.index("--workers") + 1]) if "--workers" in sys.argv else 3
  os.makedirs(OUT, exist_ok=True)
  ps = [Process(target=worker, args=(k, n, names)) for k in range(n)]
  [p.start() for p in ps]; [p.join() for p in ps]
