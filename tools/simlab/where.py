import glob, json, sys, datetime, numpy as np
from openpilot.tools.lib.logreader import LogReader
spots = {"000000ac--8d7ebc961b": [45.6, 47.3], "000000af--13d4e6ed1a": [10.4, 85.6]}
for route, miles in spots.items():
  segs = sorted(glob.glob(f"/data/tracks/{route}--*.npz"), key=lambda p: int(p.split("--")[-1][:-4]))
  T = {k: [] for k in ("t", "lat", "lon", "v", "k")}
  for p in segs:
    d = dict(np.load(p))
    if "lat" in d:
      for k in T: T[k].append(d[k])
  d = {k: np.concatenate(v) for k, v in T.items()}
  s = np.concatenate([[0], np.cumsum(np.clip(np.diff(d["t"]), 0, 0.5) * d["v"][1:])]) / 1609.34
  # wall clock: from the first GPS fix in the first segment
  off = None
  for m in LogReader(sorted(glob.glob(f"/data/logs/{route}--0/rlog.zst"))[0]):
    if m.which() == "gpsLocationExternal" and m.gpsLocationExternal.hasFix:
      off = m.gpsLocationExternal.unixTimestampMillis / 1e3 - m.logMonoTime * 1e-9; break
  for mi in miles:
    w = np.where(np.abs(s - mi) < 0.4)[0]
    i = w[np.argmax(d["k"][w])]
    when = datetime.datetime.fromtimestamp(d["t"][i] + off).strftime("%a %b %d %Y, %I:%M %p") if off else "?"
    print(json.dumps(dict(drive=route[6:8], mile=mi, lat=round(float(d["lat"][i]), 5), lon=round(float(d["lon"][i]), 5),
                          when=when, your_mph=round(float(d["v"][i]) * 2.237), radius_m=round(1 / float(d["k"][i])))))
