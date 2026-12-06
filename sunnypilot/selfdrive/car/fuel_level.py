"""
LOCAL PATCH (sickopilot, 2026-12-06): read the fuel level once per car start.

The RAV4 does not broadcast fuel level on the CAN bus the comma sees, but the engine ECU answers the standard OBD-II
request "show current data" (mode 01) for PID 0x2F (fuel tank level) and 0xA6 (odometer), tested parked 2026-12-06:
64.3 %, 183,998 mi. Requests can only be sent while the panda is still in ELM327 (diagnostics-only) safety mode, i.e.
during card startup before FirmwareQueryDone - which happens on EVERY ignition-on (pandad resets to ELM327 on each
onroad transition), also when the fingerprint comes from CarParamsCache (no comma reboot, e.g. a gas station stop).

Read-only, bounded in time (MAX_TOTAL_S worst case when the ECU does not answer), never raises.
Result: cloudlog event "fuel_level" (lands in the drive's rlog) + LAST_FILE (json) + HISTORY_FILE (jsonl).
Off switch: FLAG_DIR/fuel_query_off.
"""
import json
import os
import time

from opendbc.car.can_definitions import CanData

FLAG_DIR = os.getenv("SP_FLAG_DIR", "/data/panda_fw")
OFF_FLAG = os.path.join(FLAG_DIR, "fuel_query_off")
OUT_DIR = os.getenv("SP_FUEL_DIR", "/data/fuelscan")
LAST_FILE = os.path.join(OUT_DIR, "fuel_level.json")
HISTORY_FILE = os.path.join(OUT_DIR, "fuel_level_history.jsonl")

FUNCTIONAL_ADDR = 0x7DF            # OBD-II broadcast request
ECM_RESP_ADDR = 0x7E8              # engine ECU answer
BUS = 0
PID_FUEL, PID_ODO = 0x2F, 0xA6
TRY_S = 0.2                        # wait per request
FUEL_TRIES = 2
MAX_TOTAL_S = TRY_S * (FUEL_TRIES + 1) + 0.1


def _request(can_recv, can_send, pid, timeout=TRY_S):
  """send one mode-01 request, return the ECM's data bytes (after 41 <pid>) or None"""
  can_recv()   # drop anything queued
  can_send([CanData(FUNCTIONAL_ADDR, bytes([0x02, 0x01, pid, 0x55, 0x55, 0x55, 0x55, 0x55]), BUS)])
  end = time.monotonic() + timeout
  while time.monotonic() < end:
    for packets in can_recv(wait_for_one=True):
      for m in packets:
        d = bytes(m.dat)
        # single frame: [len, 0x41, pid, data...]
        if m.address == ECM_RESP_ADDR and m.src == BUS and len(d) >= 4 and 3 <= d[0] <= 7 and d[1] == 0x41 and d[2] == pid:
          return d[3:1 + d[0]]
  return None


def read_fuel_level(can_recv, can_send, log=None):
  """returns dict(pct=..., odo_km=...) or None. Never raises."""
  try:
    if os.path.exists(OFF_FLAG):
      return None
    t0 = time.monotonic()
    pct = None
    for _ in range(FUEL_TRIES):
      d = _request(can_recv, can_send, PID_FUEL)
      if d:
        pct = round(d[0] * 100.0 / 255.0, 1)
        break
    odo_km = None
    if pct is not None:
      d = _request(can_recv, can_send, PID_ODO)
      if d and len(d) >= 4:
        odo_km = int.from_bytes(d[:4], "big") / 10.0
    res = dict(pct=pct, odo_km=odo_km, odo_mi=round(odo_km / 1.609344, 1) if odo_km is not None else None,
               t=time.time(), ms=round((time.monotonic() - t0) * 1000))
    if log is not None:
      log(res)
    if pct is not None:
      try:
        os.makedirs(OUT_DIR, exist_ok=True)
        tmp = LAST_FILE + ".tmp"
        with open(tmp, "w") as f:
          json.dump(res, f)
        os.replace(tmp, LAST_FILE)
        with open(HISTORY_FILE, "a") as f:
          f.write(json.dumps(res) + "\n")
      except OSError:
        pass
    return res if pct is not None else None
  except Exception:
    return None
