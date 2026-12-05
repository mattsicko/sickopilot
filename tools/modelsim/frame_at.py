import json, sys, av, cv2, numpy as np
sys.path.insert(0, "/opt/sp")
from openpilot.tools.lib.logreader import LogReader
c = next(c for c in json.load(open("/data/modelsim/clips.json")) if c["id"] == sys.argv[1])
seg = c["seg"]; idx = {}
for m in LogReader(f"/data/logs/{c['route']}--{seg}/rlog.zst"):
  if m.which() == "roadEncodeIdx": idx[m.roadEncodeIdx.segmentId] = m.roadEncodeIdx.timestampSof * 1e-9
want = min(idx, key=lambda i: abs(idx[i] - c["t"]))
with av.open(f"/data/modelsim/video/{c['route']}--{seg}/fcamera.hevc", format="hevc") as v:
  for i, f in enumerate(v.decode(video=0)):
    if i == want:
      img = f.to_ndarray(format="bgr24"); break
cv2.imwrite(sys.argv[2], cv2.resize(img, (964, 604)))
print(c["id"], c["kind"], c["note"], c["v_mph"], "mph", c["lat"], c["lon"], "frame", want)
