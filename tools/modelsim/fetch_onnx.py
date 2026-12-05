# download driving_{vision,policy}.onnx for every bundle whose both halves are on GitHub LFS -> /data/modelsim/models/<short>/
import hashlib, json, os, urllib.request
OUT = "/data/modelsim/models"
cat = {b["short_name"]: b for b in json.load(open("/data/modelsim/models_v10.json"))["bundles"]}
avail = json.load(open("/data/modelsim/onnx_avail.json"))
def lfs_url(ref, f):
  t = urllib.request.urlopen(f"https://raw.githubusercontent.com/commaai/openpilot/{ref}/selfdrive/modeld/models/{f}", timeout=30).read().decode()
  oid = [l.split(":")[1] for l in t.splitlines() if l.startswith("oid")][0]; size = int([l.split()[1] for l in t.splitlines() if l.startswith("size")][0])
  req = urllib.request.Request("https://github.com/commaai/openpilot.git/info/lfs/objects/batch", method="POST",
        data=json.dumps({"operation": "download", "transfers": ["basic"], "objects": [{"oid": oid, "size": size}]}).encode(),
        headers={"Accept": "application/vnd.git-lfs+json", "Content-Type": "application/vnd.git-lfs+json"})
  o = json.load(urllib.request.urlopen(req, timeout=30))["objects"][0]
  return o["actions"]["download"]["href"], oid, size
for short, a in avail.items():
  if not (a["vision"] and a["policy"]):
    continue
  d = f"{OUT}/{short}"; os.makedirs(d, exist_ok=True)
  for f in ("driving_vision.onnx", "driving_policy.onnx"):
    p = f"{d}/{f}"
    url, oid, size = lfs_url(a["ref"], f)
    if os.path.exists(p) and os.path.getsize(p) == size:
      continue
    urllib.request.urlretrieve(url, p + ".part")
    h = hashlib.sha256(open(p + ".part", "rb").read()).hexdigest()
    assert h == oid, f"{short} {f} sha mismatch"
    os.replace(p + ".part", p)
  b = cat[short]
  json.dump({"short": short, "name": b["display_name"], "ref": a["ref"], "generation": b["generation"], "is_20hz": b["is_20hz"],
             "overrides": b.get("overrides", {}), "environment": b["environment"]}, open(f"{d}/bundle.json", "w"), indent=1)
  print(short, "ok", sum(os.path.getsize(f"{d}/{f}") for f in ("driving_vision.onnx", "driving_policy.onnx")) // 1_000_000, "MB")
