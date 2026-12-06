"""
sickopilot (2026-12-05): raw Toyota pedal and actuation readings for the driving-screen gas/brake strip.

Display only. Nothing here feeds the controls; card.py calls update() inside try/except and drops it on any error.
Read straight from CAN frames (opendbc is left untouched). 0x2C1 carries a Toyota checksum (checked on every frame);
0x226 has none (none in the DBC either), so it is only length-checked:
  0x2C1 (705) GAS_PEDAL      byte 6 x 0.5 %       driver gas pedal          (0 under cruise)
                             bytes 3-4 signed /32  ETQREAL, actual engine torque Nm (cruise or foot)
  0x226 (550) BRAKE_MODULE   bits 0-8             driver brake pressure     (0 when cruise brakes)
                             byte 6 != 0           brakes applied, by the driver OR by cruise
Checked on drive 000000b5 (2026-12-04): foot braking -> flag 100 %, pressure 45-75; cruise braking < -0.8 m/s^2 ->
flag 90 %, pressure 0; cruise accelerating -> torque ~160 Nm; holding highway speed ~60-100 Nm.
"""
GAS_ADDR, BRAKE_ADDR = 0x2C1, 0x226
STALE_NS = 500_000_000


def _checksum_ok(address: int, dat: bytes) -> bool:
  if len(dat) != 8:
    return False
  s = len(dat) + (address & 0xFF) + (address >> 8)
  return (s + sum(dat[:-1])) & 0xFF == dat[-1]


class PedalReadings:
  def __init__(self, CP):
    secoc = False
    try:
      from opendbc.car.toyota.values import ToyotaFlags
      secoc = bool(CP.flags & ToyotaFlags.SECOC.value)
    except Exception:
      pass
    self.enabled = CP.brand == "toyota" and not secoc
    self.gas = 0.0
    self.brake_pressure = 0.0
    self.torque = 0.0
    self.brakes_applied = False
    self._t_gas = -STALE_NS
    self._t_brake = -STALE_NS
    self._t_now = 0

  def update(self, can_list, CS_SP) -> None:
    if not self.enabled:
      return
    for nanos, frames in can_list:
      self._t_now = max(self._t_now, nanos)
      for f in frames:
        # can_capnp_to_list gives (address, dat, src) tuples (fixed 2026-12-06: .src on a tuple disabled the strip)
        address, d, src = (f.address, f.dat, f.src) if hasattr(f, "address") else f
        if src != 0 or (address != GAS_ADDR and address != BRAKE_ADDR):
          continue
        if len(d) != 8:
          continue
        if address == GAS_ADDR:
          if not _checksum_ok(address, d):
            continue
          self.gas = d[6] * 0.005
          self.torque = int.from_bytes(d[3:5], "big", signed=True) / 32.0
          self._t_gas = nanos
        else:
          self.brake_pressure = float((d[0] & 0x01) << 8 | d[1])
          self.brakes_applied = d[6] != 0
          self._t_brake = nanos
    now = self._t_now
    valid = (now - self._t_gas) < STALE_NS and (now - self._t_brake) < STALE_NS
    CS_SP.pedalDataValid = valid
    if valid:
      CS_SP.pedalGas = self.gas
      CS_SP.pedalBrakePressure = self.brake_pressure
      CS_SP.engineTorque = self.torque
      CS_SP.brakesApplied = self.brakes_applied
