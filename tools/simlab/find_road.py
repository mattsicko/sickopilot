import glob, os, sys
from multiprocessing import Pool
from collections import Counter
from openpilot.tools.lib.logreader import LogReader
KEYS = [k.lower() for k in sys.argv[1:]]
def one(p):
  names = Counter(); hits = []
  try:
    for m in LogReader(p):
      if m.which() == "liveMapDataSP":
        n = m.liveMapDataSP.roadName
        if n:
          names[n] += 1
          if any(k in n.lower() for k in KEYS): hits.append(n)
  except Exception:
    pass
  return p.split("/")[-2], names, Counter(hits)
if __name__ == "__main__":
  segs = sorted(glob.glob("/data/logs/*/rlog.zst"))
  with Pool(os.cpu_count()) as pool:
    res = pool.map(one, segs, chunksize=4)
  allnames = Counter()
  for s, n, h in res:
    allnames.update(n)
    if h: print(s, dict(h))
  print("segments with any road names:", sum(1 for _, n, _ in res if n), "of", len(res))
  print("most common names:", allnames.most_common(8))
