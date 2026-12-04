"""find CAN bits that toggle ~1-2 Hz only while the blinker stalk is on"""
import sys, glob, numpy as np
from collections import defaultdict
from openpilot.tools.lib.logreader import LogReader
segs = sorted(glob.glob("/data/logs/*/rlog.zst"))[::-1]
found = 0
for p in segs:
  frames = defaultdict(list)   # (bus,addr) -> [(t, int)]
  blk = []
  for m in LogReader(p):
    w = m.which()
    if w == "carState":
      blk.append((m.logMonoTime*1e-9, int(m.carState.leftBlinker) + 2*int(m.carState.rightBlinker)))
    elif w == "can":
      t = m.logMonoTime*1e-9
      for c in m.can:
        if c.src < 3:
          frames[(c.src, c.address)].append((t, int.from_bytes(bytes(c.dat).ljust(8, b"\0")[:8], "big")))
  b = np.array(blk)
  if not len(b) or b[:, 1].sum() == 0:
    continue
  on_frac = np.mean(b[:, 1] > 0)
  if on_frac < 0.03: continue
  print(p, "blinker on frac", round(on_frac, 3), flush=True)
  res = []
  for key, fr in frames.items():
    a = np.array(fr, dtype=object)
    t = np.array([x[0] for x in fr]); v = [x[1] for x in fr]
    if len(t) < 100: continue
    st = np.interp(t, b[:, 0], b[:, 1]) > 0.5
    for bit in range(64):
      bits = np.array([(x >> (63 - bit)) & 1 for x in v])
      tog = np.flatnonzero(np.diff(bits)) 
      if len(tog) < 6: continue
      on_tog = st[tog].sum(); off_tog = (~st[tog]).sum()
      if on_tog < 6 or off_tog > on_tog * 0.1: continue
      dt = np.diff(t[tog][st[tog]])
      dt = dt[dt < 2]
      if len(dt) < 4: continue
      md = float(np.median(dt))
      if not (0.25 <= md <= 0.6) or np.mean(np.abs(dt - md) < 0.08) < 0.7: continue
      res.append((on_tog, key, bit, round(float(np.median(dt)), 3), off_tog))
  for r in sorted(res, reverse=True)[:15]:
    print("  bus %d addr %d (0x%x) bit %d: toggles on %d, off %d, half-period %.3fs" % (r[1][0], r[1][1], r[1][1], r[2], r[0], r[4], r[3]))
  found += 1
  if found >= 4: break
