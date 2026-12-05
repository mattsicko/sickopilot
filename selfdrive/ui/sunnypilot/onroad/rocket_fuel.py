"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

LOCAL PATCH (sickopilot): gas/brake strip along the left edge, filled from the bottom by how hard the car is
actually accelerating or braking.

2026-12-05: uses the car's real readings (carStateSP, from sunnypilot/selfdrive/car/pedal_readings.py):
  foot on the brake  -> bright red,   fill = brake pressure (raw ~50 for normal stops, full at 150)
  foot on the gas    -> bright green, fill = gas pedal position (full at 60 %)
  cruise braking     -> dim red, shown while the car reports its brakes applied; fill = measured deceleration
                        (the pressure sensor is on the pedal side, so it reads 0 when cruise brakes)
  cruise pushing     -> dim green, fill = actual engine torque (full at 240 Nm; the 2.5 L makes ~250)
  coasting           -> blue, full height (as before)
If those readings are missing (older car code, other car), falls back to the 2026-12-04 logic: pressed/not pressed
for the pedals and cruise's acceleration request (carControl.actuators.accel).
"""
import pyray as rl

from openpilot.selfdrive.ui.ui_state import ui_state

WIDTH = 30
BRAKE_FULL = 150.0          # raw brake pressure for a full bar
GAS_FULL = 0.60             # gas pedal fraction for a full bar
TORQUE_FULL = 240.0         # Nm
DECEL_FULL = 2.5            # m/s^2 cruise braking for a full bar
TORQUE_ON, TORQUE_OFF = 15.0, 8.0     # Nm: engine pushing (hysteresis)
FOOT_BRAKE_MIN = 3.0        # raw pressure that counts as a foot on the brake
FOOT_GAS_MIN = 0.02
MIN_FILL = 0.08             # always show a sliver while active
SMOOTH = 0.35
BRAKE_HOLD_FRAMES = 6       # keep cruise-braking red ~0.3 s after the brakes-applied flag drops (no blinking)

# old (request-based) thresholds, used only by the fallback
GAS_ON, GAS_OFF = 0.10, 0.05
BRAKE_ON, BRAKE_OFF = -0.50, -0.40

TRACK = rl.Color(255, 255, 255, 35)
COLORS = {
  ("gas", True): rl.Color(0, 220, 80, 230),
  ("brake", True): rl.Color(240, 40, 40, 235),
  ("gas", False): rl.Color(0, 200, 80, 130),
  ("brake", False): rl.Color(230, 50, 50, 140),
  ("coast", False): rl.Color(40, 130, 255, 170),
}


def _clip(x: float) -> float:
  return max(MIN_FILL, min(1.0, x))


class RocketFuel:
  def __init__(self):
    self.state = "coast"
    self.foot = False
    self.fill = 1.0
    self._target = 1.0
    self._req = 0.0
    self._pushing = False
    self._brake_hold = 0

  def _update_real(self, cs, sp, long_active: bool) -> None:
    if cs.brakePressed or sp.pedalBrakePressure > FOOT_BRAKE_MIN:
      self.state, self.foot, self._target = "brake", True, _clip(sp.pedalBrakePressure / BRAKE_FULL)
      return
    if cs.gasPressed or sp.pedalGas > FOOT_GAS_MIN:
      self.state, self.foot, self._target = "gas", True, _clip(sp.pedalGas / GAS_FULL)
      return
    self.foot = False
    self._pushing = sp.engineTorque > (TORQUE_OFF if self._pushing else TORQUE_ON)
    self._brake_hold = BRAKE_HOLD_FRAMES if (long_active and sp.brakesApplied) else max(0, self._brake_hold - 1)
    if long_active and self._brake_hold > 0:
      self.state, self._target = "brake", _clip(-cs.aEgo / DECEL_FULL)
    elif long_active and self._pushing:
      self.state, self._target = "gas", _clip(sp.engineTorque / TORQUE_FULL)
    else:
      self.state, self._target = "coast", 1.0

  def _update_fallback(self, cs, cc) -> None:
    self._target = 1.0
    if cs.brakePressed:
      self.state, self.foot = "brake", True
      return
    if cs.gasPressed:
      self.state, self.foot = "gas", True
      return
    self.foot = False
    if not cc.longActive:
      self.state = "coast"
      return
    self._req += (cc.actuators.accel - self._req) * 0.3   # light smoothing (UI frames)
    a = self._req
    if self.state == "gas":
      self.state = "gas" if a > GAS_OFF else ("brake" if a < BRAKE_ON else "coast")
    elif self.state == "brake":
      self.state = "brake" if a < BRAKE_OFF else ("gas" if a > GAS_ON else "coast")
    else:
      self.state = "gas" if a > GAS_ON else ("brake" if a < BRAKE_ON else "coast")

  def _update(self, sm) -> None:
    cs, cc = sm['carState'], sm['carControl']
    prev = self.state
    sp = sm['carStateSP'] if sm.recv_frame['carStateSP'] > 0 else None
    if sp is not None and sp.pedalDataValid:
      self._update_real(cs, sp, cc.longActive)
    else:
      self._update_fallback(cs, cc)
    if self.state != prev:
      self.fill = self._target          # new colour: jump, then follow smoothly
    else:
      self.fill += (self._target - self.fill) * SMOOTH

  def render(self, rect: rl.Rectangle, sm) -> None:
    if not ui_state.rocket_fuel:
      return
    self._update(sm)
    x, y, h = int(rect.x), int(rect.y), int(rect.height)
    if self.state == "coast":
      rl.draw_rectangle(x, y, WIDTH, h, COLORS[("coast", False)])
      return
    fh = int(h * self.fill)
    rl.draw_rectangle(x, y, WIDTH, h - fh, TRACK)
    rl.draw_rectangle(x, y + h - fh, WIDTH, fh, COLORS[(self.state, self.foot)])
