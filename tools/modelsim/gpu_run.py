#!/usr/bin/env python3
"""stage 2 on the GPU box (matt-HP, GTX 1660 Ti): pull models/jobs/video from dellprox, run every model on the GPU,
push results back to dellprox <REMOTE>/out/<outdir>/.
  MODELSIM_ROOT="/run/media/matt/Samsung Evo/modelsim" venv/bin/python tools/gpu_run.py [MODELS|all] [--jobs ID,ID] [--out clips]"""
import os, subprocess, sys, time
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import modelsim as ms  # noqa: E402

ROOT = ms.ROOT
REMOTE = "root@192.168.68.81:/mnt/hdd/sickopilot/modelsim"
CUDA = [("CUDAExecutionProvider", {"device_id": 0, "arena_extend_strategy": "kSameAsRequested"}), "CPUExecutionProvider"]


def rsync(src, dst, *extra):
  subprocess.run(["rsync", "-a", *extra, src, dst], check=True)


if __name__ == "__main__":
  args = [a for a in sys.argv[1:] if not a.startswith("--")]
  outname = sys.argv[sys.argv.index("--out") + 1] if "--out" in sys.argv else "clips_gpu"
  if outname in args: args.remove(outname)
  if "--part" in sys.argv: args.remove(sys.argv[sys.argv.index("--part") + 1])
  only = sys.argv[sys.argv.index("--jobs") + 1].split(",") if "--jobs" in sys.argv else None
  if only and only[0] in args: args.remove(only[0] if len(only) == 1 else ",".join(only))
  rsync(f"{REMOTE}/models/", f"{ROOT}/models/")
  rsync(f"{REMOTE}/jobs/", f"{ROOT}/jobs/")
  names = sorted(os.listdir(f"{ROOT}/models")) if not args or args[0] == "all" else args[0].split(",")
  t = time.time()
  models = [ms.Model(n, 2, CUDA) for n in names]
  print(f"{len(models)} models loaded in {time.time() - t:.0f} s; providers {models[0].vis.get_providers()[:1]}", flush=True)
  out = f"{ROOT}/out/{outname}"; os.makedirs(out, exist_ok=True)
  jobs = sorted(f[:-4] for f in os.listdir(f"{ROOT}/jobs") if f.endswith(".npz"))
  if "--reverse" in sys.argv:   # work from the end while simlab works from the start
    jobs = jobs[::-1]
  if "--part" in sys.argv:      # --part k/n: this process takes every n-th job starting at k
    k, n = map(int, sys.argv[sys.argv.index("--part") + 1].split("/")); jobs = jobs[k::n]
  done_remote = set()
  if "--skip-remote" in sys.argv:   # clips simlab already finished (all models present in out/clips)
    ls = subprocess.run(["ssh", REMOTE.split(":")[0], f"ls {REMOTE.split(':')[1]}/out/clips"], capture_output=True, text=True).stdout.split()
    have = set(ls); done_remote = {j for j in jobs if all(f"{j}_{n}.npz" in have for n in names)}
  for jid in jobs:
    if only and jid not in only:
      continue
    if jid in done_remote or all(os.path.exists(f"{out}/{jid}_{n}.npz") for n in names):
      continue
    job = dict(np.load(f"{ROOT}/jobs/{jid}.npz"))
    route = str(job["route"])
    for s in sorted(set(job["seg"].astype(int).tolist())):
      os.makedirs(f"{ROOT}/video/{route}--{s}", exist_ok=True)
      rsync(f"{REMOTE}/video/{route}--{s}/", f"{ROOT}/video/{route}--{s}/")
    t = time.time()
    ms.infer(models, job, route, f"{ROOT}/video", out, jid)
    rsync(f"{out}/", f"{REMOTE}/out/{outname}/", "--include", f"{jid}_*", "--exclude", "*", "--chown=100000:100000")
    print(f"{jid}: {len(job['fid'])} frames x {len(models)} models in {time.time() - t:.0f} s", flush=True)
