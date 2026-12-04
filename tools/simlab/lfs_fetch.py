import json, os, sys, urllib.request, glob
root = "/opt/sp/third_party/acados/x86_64"
ptrs = {}
for p in glob.glob(root + "/lib/*") + [root + "/t_renderer"]:
  if os.path.islink(p): continue
  s = open(p, "rb").read(300)
  if s.startswith(b"version https://git-lfs"):
    d = dict(l.split(" ", 1) for l in s.decode().strip().splitlines())
    ptrs[p] = (d["oid"].split(":")[1], int(d["size"]))
print(len(ptrs), "pointer files")
for repo in ["commaai/openpilot", "sunnypilot/sunnypilot"][:1]:
  req = {"operation": "download", "transfers": ["basic"], "objects": [{"oid": o, "size": s} for o, s in ptrs.values()]}
  r = urllib.request.Request(f"https://github.com/{repo}.git/info/lfs/objects/batch", data=json.dumps(req).encode(),
                             headers={"Accept": "application/vnd.git-lfs+json", "Content-Type": "application/vnd.git-lfs+json"})
  resp = json.load(urllib.request.urlopen(r, timeout=60))
  urls = {o["oid"]: o["actions"]["download"]["href"] for o in resp["objects"] if "actions" in o}
  print(repo, "has", len(urls), "of", len(ptrs))
  for p, (oid, size) in ptrs.items():
    if oid in urls:
      data = urllib.request.urlopen(urls[oid], timeout=120).read()
      assert len(data) == size
      open(p, "wb").write(data); os.chmod(p, 0o755); print("  ok", os.path.basename(p), size)
    else:
      print("  MISSING", os.path.basename(p))
