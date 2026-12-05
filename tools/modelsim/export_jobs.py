#!/usr/bin/env python3
"""stage 1 for the GPU box (simlab): one job per clip -> /data/modelsim/jobs/<clip>.npz (+ TRUTH/LOGGED in out/clips)
  export_jobs.py                      every clip in clips.json
  export_jobs.py --clip ID ROUTE S0 S1   one ad-hoc job (whole segments), e.g. the parity test"""
import json, os, sys
from multiprocessing import Pool
sys.path.insert(0, "/data/modelsim/tools")
import modelsim as ms  # noqa: E402
ROOT = ms.ROOT


def one(c):
  if os.path.exists(f"{ROOT}/jobs/{c['id']}.npz"):
    return c["id"], "exists"
  job, truth, logged = ms.plan_clip(c["route"], c["seg0"], c["seg1"], c.get("t0"), c.get("t1"))
  ms.save_plan(job, truth, logged, c["route"], f"{ROOT}/out/clips", c["id"], job_dir=f"{ROOT}/jobs")
  return c["id"], f"{len(job['fid'])} frames"


if __name__ == "__main__":
  if "--clip" in sys.argv:
    i = sys.argv.index("--clip"); cid, route, s0, s1 = sys.argv[i + 1:i + 5]
    print(one(dict(id=cid, route=route, seg0=int(s0), seg1=int(s1))))
  else:
    with Pool(4) as p:
      for r in p.imap_unordered(one, json.load(open(f"{ROOT}/clips.json"))):
        print(*r, flush=True)
