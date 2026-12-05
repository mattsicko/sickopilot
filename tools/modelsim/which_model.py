import sys, glob
from openpilot.tools.lib.logreader import LogReader
for r in sys.argv[1:]:
  p = sorted(glob.glob(f"/data/logs/{r}--*/rlog.zst"), key=lambda p: int(p.split("--")[-1].split("/")[0]))[1]
  name = "?"
  for m in LogReader(p):
    w = m.which()
    if w == "modelManagerSP":
      b = m.modelManagerSP.activeBundle; name = f"{b.internalName} | {b.displayName}"; break
    if w == "initData":
      for e in m.initData.params.entries:
        if e.key == "ModelManager_ActiveBundle":
          name = "param: " + bytes(e.value)[:160].decode(errors="replace")
  print(r[6:8], name)
