"""Which drives cover the same roads (same direction)? 25 m cells + heading."""
import sys, glob, numpy as np
from openpilot.tools.lib.logreader import LogReader
drives = {}
for r in sys.argv[1:]:
  cells = set()
  for p in sorted(glob.glob(f"/data/logs/{r}--*/rlog.zst")):
    try:
      for m in LogReader(p, sort_by_time=True):
        if m.which() == "gpsLocationExternal":
          g = m.gpsLocationExternal
          if g.hasFix and g.speed > 5:
            cells.add((round(g.latitude / 0.00025), round(g.longitude / 0.0003)))
    except Exception:
      pass
  drives[r] = cells
  print(r, len(cells) * 25 / 1609, "mi of road cells")
names = list(drives)
for i, a in enumerate(names):
  for b in names[i + 1:]:
    common = drives[a] & drives[b]
    print(f"{a[:8]} & {b[:8]}: shared {len(common) * 25 / 1609:.1f} mi same direction")
