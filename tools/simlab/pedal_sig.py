import glob, numpy as np
from openpilot.tools.lib.logreader import LogReader
segs = sorted(glob.glob("/data/logs/000000b0--*/rlog.zst"))[:6]
dbc = "toyota_nodsu_pt_generated"
for p in segs:
  rows = []; st = {}; bla = 0; net = float("nan")
  for m in LogReader(p, sort_by_time=True):
    w = m.which()
    if w == "can":
      for c in m.can:
        if c.src != 0: continue
        if c.address == 951: d = bytes(c.dat); bla = (d[2] >> 2) & 1
        elif c.address == 865: d = bytes(c.dat); net = (d[6] | d[7] << 8) * 0.0002 - 6.5536
    elif w == "carControl":
      st["en"] = m.carControl.longActive; st["acc"] = m.carControl.actuators.accel
    elif w == "carState" and "en" in st:
      cs = m.carState
      rows.append((st["en"], st["acc"], cs.aEgo, cs.vEgo, cs.gasPressed, cs.brakePressed,
                   bla, net))
  r = np.array(rows, dtype=float)
  if not len(r): continue
  en = (r[:, 0] > 0) & (r[:, 3] > 3)
  bl = r[:, 6] > 0
  print(p.split("/")[-2], "frames", len(r), "engaged", en.sum(), "brakelightsACC on (engaged)", (bl & en).sum())
  if en.sum():
    for lo, hi in [(-9, -1), (-1, -0.5), (-0.5, -0.25), (-0.25, 0), (0, 0.25), (0.25, 9)]:
      s = en & (r[:, 1] >= lo) & (r[:, 1] < hi)
      if s.sum():
        print(f"   cmd accel {lo:5}..{hi:4}: n {s.sum():5}  brakeACC on {np.mean(bl[s]):.2f}  ACCEL_NET mean {np.mean(r[s,7]):+.2f}  aEgo {np.mean(r[s,2]):+.2f}")
  print("   ACCEL_NET range", np.round(np.percentile(r[:, 7], [1, 50, 99]), 2), " gasPressed", int(r[:, 4].sum()), "brakePressed", int(r[:, 5].sum()), "brakeACC while not engaged", int((bl & ~en).sum()))
