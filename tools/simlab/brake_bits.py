import glob, numpy as np
from openpilot.tools.lib.logreader import LogReader
segs = sorted(glob.glob("/data/logs/*/rlog.zst"))
hard_seen = 0
for p in segs[::-1]:
  st = {}; rows = []; esp = None; net = np.nan
  for m in LogReader(p, sort_by_time=True):
    w = m.which()
    if w == "can":
      for c in m.can:
        if c.src == 0 and c.address == 951: esp = int.from_bytes(bytes(c.dat).ljust(8, b"\0"), "big")
        elif c.src == 0 and c.address == 865: d = bytes(c.dat); net = (d[6] | d[7] << 8) * 0.0002 - 6.5536
    elif w == "carControl":
      st["en"] = m.carControl.longActive; st["acc"] = m.carControl.actuators.accel
    elif w == "carState" and "en" in st and esp is not None:
      rows.append((st["en"], st["acc"], m.carState.aEgo, m.carState.brakePressed, esp, net, m.carState.vEgo))
  if not rows: continue
  en = np.array([r[0] for r in rows]); acc = np.array([r[1] for r in rows]); bp = np.array([r[3] for r in rows])
  esp = np.array([r[4] for r in rows], dtype=np.uint64); net = np.array([r[5] for r in rows]); a = np.array([r[2] for r in rows])
  hard = en & (acc < -1.0); calm = en & (acc > -0.1)
  drv = bp & ~en
  if hard.sum() < 20 and drv.sum() < 20: continue
  print(p.split("/")[-2], "hard cmd frames", hard.sum(), "min cmd", round(acc.min(), 2), "driver brake frames", drv.sum())
  for bit in range(64):
    b = ((esp >> np.uint64(63 - bit)) & np.uint64(1)).astype(bool)
    fh = b[hard].mean() if hard.sum() else np.nan; fc = b[calm].mean() if calm.sum() else np.nan; fd = b[drv].mean() if drv.sum() else np.nan
    fo = b[~en & ~bp].mean() if (~en & ~bp).sum() else np.nan
    if np.nanmax([abs(fh - fc), abs(fd - fo)]) > 0.3:
      print(f"   ESP bit {bit} (motorola start {(bit//8)*8 + 7 - bit%8}): hard-cmd {fh:.2f} calm {fc:.2f} | driver-brake {fd:.2f} no-brake {fo:.2f}")
  if hard.sum():
    print("   ACCEL_NET during hard cmd:", np.round(np.nanmean(net[hard]), 2), " cmd", np.round(acc[hard].mean(), 2), " aEgo", np.round(a[hard].mean(), 2))
  hard_seen += 1
  if hard_seen >= 4: break
