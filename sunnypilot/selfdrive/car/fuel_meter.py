"""
LOCAL PATCH (sickopilot, 2026-12-06): live fuel meter for the RAV4 (gas 2.5 L A25A, TSS2) - display only.

Fuel flow (the car has no fuel-rate signal; OBD PID 0x5E is unsupported):
  0x361 byte 1 = engine load, linear in torque (~0.5 x (torque + 36 Nm)), floor ~17-20 during fuel cut
  0x1C4 bytes 0-1 = RPM (signed, x 0.78125)
  fuel g/s = K x b1 x rpm   (b1 > FUEL_CUT_B1), K = 2 x 2pi/60 / (ETA x 43.4 kJ/g)       (Willans line)
  ETA = 0.41 calibrated on two fully logged Fuelio tanks (pump 12.39 / 12.22 gal, estimate within 0.3 % after
  calibration); warm idle checks against the ECU's own air flow (MAF 2.8 g/s / 14.7 = 0.190 g/s vs 0.198 g/s).
Tank level: the ECU's fuel level read at car start (fuel_level.py, OBD PID 0x2F) minus the fuel burned since; when
no reading came in, it continues from the last saved level.
Tank MPG (2026-12-06, Matt): miles / gallons since the last fill-up, carried across drives in the state; reset when this
start's ECU reading is >= FILL_JUMP points above the level the previous drive ended at (then logged to FILLUPS_FILE
with the dash odometer).
Range: gallons left x a running-average MPG (forgets over ~AVG_FORGET_MI miles; seeded with Fuelio's 29.7 mpg).
Dash odometer (2026-12-06): 0x611 UI_SETTING bytes 4-7 & 0xFFFFF = whole miles, the number on the dash / in Fuelio,
broadcast ~1 Hz (the ECU's OBD odometer runs ~4 mi ahead). The first one seen this drive is added to this start's
fuel reading (HISTORY_FILE last line, key dash_odo_mi) so fill-ups line up with Fuelio; the latest is in the state.
Outputs: SHM_FILE (json, 1 Hz) for the driving screen; STATE_FILE (json, every PERSIST_S) = the "parked" values once
the car is turned off (card stops with the ignition), synced by sdr when the comma is home. card.py drops it on any error.
"""
import json
import math
import os
import time

OUT_DIR = os.getenv("SP_FUEL_DIR", "/data/fuelscan")
STATE_FILE = os.path.join(OUT_DIR, "fuel_state.json")
HISTORY_FILE = os.path.join(OUT_DIR, "fuel_level_history.jsonl")
FILLUPS_FILE = os.path.join(OUT_DIR, "fillups.jsonl")
SHM_FILE = os.getenv("SP_FUEL_SHM", "/dev/shm/sp_fuel")

LOAD_ADDR, RPM_ADDR, ODO_ADDR = 0x361, 0x1C4, 0x611
ETA = 0.41
LHV_J_PER_G = 43400.0
K_G_PER_S = 2.0 * 2.0 * math.pi / 60.0 / (ETA * LHV_J_PER_G)   # per (b1 x rpm)
FUEL_CUT_B1 = 20
G_PER_GAL = 745.0 * 3.785411784
TANK_GAL = 14.5                    # 2019+ RAV4 gas
TRUE_SPEED = 1.0113                # vEgo reads ~1.1 % high on this car (GPS-checked 2026-12-03)
M_PER_MI = 1609.344
AVG_FORGET_MI = 300.0
FILL_JUMP = 10.0                   # tank-% points: a start reading this far above the last level = filled up
SEED_MPG, SEED_MI = 29.7, 300.0
INST_WINDOW_S = 5.0
PUBLISH_S = 1.0
PERSIST_S = 10.0                   # the last write before the ignition goes off = the parked values
MAX_DT_NS = 200_000_000


def _write_json(path, obj):
  tmp = path + ".tmp"
  with open(tmp, "w") as f:
    json.dump(obj, f)
  os.replace(tmp, path)


class FuelMeter:
  def __init__(self, CP, start_reading=None):
    self.enabled = CP.brand == "toyota" and "RAV4" in str(CP.carFingerprint) and "HYBRID" not in str(CP.carFingerprint)
    self.rpm = 0.0
    self._t_load = None
    self._t_dist = None
    self.trip_g = 0.0
    self.trip_m = 0.0
    self._inst = []                 # (t_s, dm, dg) per 0.5 s bucket
    self._bucket = [0.0, 0.0, 0.0]
    self._t_pub = 0.0
    self._t_persist = time.monotonic()
    prev = {}
    try:
      with open(STATE_FILE) as f:
        prev = json.load(f)
    except (OSError, ValueError):
      pass
    self.avg_mi = float(prev.get("avg_mi", SEED_MI))
    self.avg_gal = float(prev.get("avg_gal", SEED_MI / SEED_MPG))
    if start_reading and start_reading.get("pct") is not None:
      self.start_pct, self.start_src = float(start_reading["pct"]), "ecu"
      self.odo_mi = start_reading.get("odo_mi")
    elif prev.get("level_pct") is not None:
      self.start_pct, self.start_src = float(prev["level_pct"]), "carried"
      self.odo_mi = prev.get("odo_mi")
    else:
      self.start_pct, self.start_src = None, "none"
      self.odo_mi = None
    self.prev_level = prev.get("level_pct")
    # tank totals since the last fill-up (state holds them including the previous drive)
    self.tank_mi0 = float(prev.get("tank_mi", 0.0))
    self.tank_gal0 = float(prev.get("tank_gal", 0.0))
    self.filled = bool(self.start_src == "ecu" and self.prev_level is not None and
                       self.start_pct - float(self.prev_level) >= FILL_JUMP)
    if self.filled:
      self.tank_mi0 = self.tank_gal0 = 0.0
      self._fill = dict(t=time.time(), before_pct=round(float(self.prev_level), 1), after_pct=self.start_pct,
                        est_gal_added=round((self.start_pct - float(self.prev_level)) / 100.0 * TANK_GAL, 2),
                        last_tank_mi=round(float(prev.get("tank_mi", 0.0)), 1),
                        last_tank_gal=round(float(prev.get("tank_gal", 0.0)), 3),
                        last_tank_mpg=prev.get("tank_mpg"))
    self.dash_odo = None
    self.dash_odo_start = None
    self._reading_t = start_reading.get("t") if (start_reading and start_reading.get("pct") is not None) else None
    os.makedirs(OUT_DIR, exist_ok=True)

  # ---------- per card frame ----------
  def update(self, can_list, v_ego) -> None:
    if not self.enabled:
      return
    for nanos, frames in can_list:
      for f in frames:
        address, d, src = (f.address, f.dat, f.src) if hasattr(f, "address") else f
        if src != 0:
          continue
        if address == RPM_ADDR and len(d) >= 2:
          self.rpm = max(int.from_bytes(d[0:2], "big", signed=True) * 0.78125, 0.0)
        elif address == ODO_ADDR and len(d) == 8:
          odo = int.from_bytes(d[4:8], "big") & 0xFFFFF
          if 1000 < odo < 999999:
            self.dash_odo = odo
            if self.dash_odo_start is None:
              self.dash_odo_start = odo
              self._tag_reading(odo)
              self._log_fill(odo)
        elif address == LOAD_ADDR and len(d) >= 2:
          if self._t_load is not None and 0 < nanos - self._t_load < MAX_DT_NS:
            b1 = d[1]
            if b1 > FUEL_CUT_B1 and self.rpm > 400:
              dg = K_G_PER_S * b1 * self.rpm * (nanos - self._t_load) * 1e-9
              self.trip_g += dg
              self._bucket[2] += dg
          self._t_load = nanos
      # distance on the frame clock
      if self._t_dist is not None and 0 < nanos - self._t_dist < MAX_DT_NS:
        dm = max(v_ego, 0.0) / TRUE_SPEED * (nanos - self._t_dist) * 1e-9
        self.trip_m += dm
        self._bucket[1] += dm
      self._t_dist = nanos
    now = time.monotonic()
    if now - self._bucket[0] >= 0.5:
      self._inst.append(tuple(self._bucket))
      self._bucket = [now, 0.0, 0.0]
      while self._inst and now - self._inst[0][0] > INST_WINDOW_S:
        self._inst.pop(0)
    if now - self._t_pub >= PUBLISH_S:
      self._t_pub = now
      self._publish(now)

  def _log_fill(self, odo):
    if not self.filled or getattr(self, "_fill_logged", False):
      return
    self._fill_logged = True
    try:
      with open(FILLUPS_FILE, "a") as f:
        f.write(json.dumps(dict(self._fill, dash_odo_mi=odo)) + "\n")
    except OSError:
      pass

  def _tag_reading(self, odo):
    """add the dash odometer to this start's ECU reading (last history line), once"""
    if self._reading_t is None:
      return
    try:
      with open(HISTORY_FILE) as f:
        lines = f.read().splitlines()
      if not lines:
        return
      last = json.loads(lines[-1])
      if abs(last.get("t", 0) - self._reading_t) > 1.0 or "dash_odo_mi" in last:
        return
      last["dash_odo_mi"] = odo
      lines[-1] = json.dumps(last)
      tmp = HISTORY_FILE + ".tmp"
      with open(tmp, "w") as f:
        f.write("\n".join(lines) + "\n")
      os.replace(tmp, HISTORY_FILE)
    except (OSError, ValueError):
      pass

  # ---------- numbers ----------
  def trip_gal(self):
    return self.trip_g / G_PER_GAL

  def trip_mi(self):
    return self.trip_m / M_PER_MI

  def level_pct(self):
    if self.start_pct is None:
      return None
    return max(self.start_pct - self.trip_gal() / TANK_GAL * 100.0, 0.0)

  def tank_mi(self):
    return self.tank_mi0 + self.trip_mi()

  def tank_gal(self):
    return self.tank_gal0 + self.trip_gal()

  def tank_mpg(self):
    return self.tank_mi() / self.tank_gal() if self.tank_gal() > 0.1 else None

  def avg_mpg(self):
    mi = self.avg_mi + self.trip_mi()
    gal = self.avg_gal + self.trip_gal()
    return mi / gal if gal > 0.05 else SEED_MPG

  def snapshot(self):
    lvl = self.level_pct()
    gal_left = lvl / 100.0 * TANK_GAL if lvl is not None else None
    avg = self.avg_mpg()
    dm = sum(b[1] for b in self._inst) / M_PER_MI
    dg = sum(b[2] for b in self._inst) / G_PER_GAL
    span_h = max(len(self._inst) * 0.5, 0.5) / 3600.0
    inst = (dm / dg) if dg > 1e-5 else None          # None = coasting in fuel cut (infinite mpg)
    return dict(level_pct=round(lvl, 1) if lvl is not None else None,
                gal_left=round(gal_left, 2) if gal_left is not None else None,
                range_mi=round(gal_left * avg) if gal_left is not None else None,
                avg_mpg=round(avg, 1), inst_mpg=round(min(inst, 99.9), 1) if inst is not None else None,
                gph=round(dg / span_h, 2), trip_mi=round(self.trip_mi(), 2), trip_gal=round(self.trip_gal(), 3),
                trip_mpg=round(self.trip_mi() / self.trip_gal(), 1) if self.trip_gal() > 0.02 else None,
                start_pct=self.start_pct, start_src=self.start_src, odo_mi_start=self.odo_mi,
                dash_odo_mi=self.dash_odo, dash_odo_start=self.dash_odo_start,
                tank_mi=round(self.tank_mi(), 2), tank_gal=round(self.tank_gal(), 4),
                tank_mpg=round(self.tank_mpg(), 1) if self.tank_mpg() is not None else None,
                filled_this_start=self.filled, moving=bool(dm > 0.0005), t=time.time())

  def _publish(self, now):
    snap = self.snapshot()
    try:
      _write_json(SHM_FILE, snap)
    except OSError:
      pass
    if now - self._t_persist >= PERSIST_S:
      self._t_persist = now
      self.persist(snap)

  def persist(self, snap=None):
    snap = snap or self.snapshot()
    # running average forgets old miles: scale both sums by exp(-trip miles / AVG_FORGET_MI) once the trip is folded in
    tm, tg = self.trip_mi(), self.trip_gal()
    f = math.exp(-tm / AVG_FORGET_MI)
    # (self.avg_mi/avg_gal stay the pre-trip base, so repeated persists during one drive never double count)
    state = dict(snap, avg_mi=round(self.avg_mi * f + tm, 3), avg_gal=round(self.avg_gal * f + tg, 4),
                 odo_mi=self.odo_mi)
    try:
      _write_json(STATE_FILE, state)
    except OSError:
      pass
