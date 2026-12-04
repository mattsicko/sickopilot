"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

LOCAL PATCH (sickopilot, 2026-12-04): the acceleration bar is replaced by a simple pedal-state strip along the left edge:
  green = accelerating (your foot on the gas, or cruise asking the engine to push)
  red   = braking      (your foot on the brake, or cruise asking for more slowing than coasting gives)
  blue  = coasting     (neither)
Cruise's request is carControl.actuators.accel; on the RAV4 the car's own ACCEL_NET follows it closely (checked in logs).
The car's "brake lights from ACC" bit never turns on on this RAV4, so the brake side uses the request instead.
Thresholds have a little hysteresis so the colour doesn't flicker at the edges.
"""
import pyray as rl

from openpilot.selfdrive.ui.ui_state import ui_state

GAS_ON, GAS_OFF = 0.10, 0.05          # m/s^2 cruise request: engine pushing
BRAKE_ON, BRAKE_OFF = -0.50, -0.40    # m/s^2: slowing harder than coasting in gear -> brakes
WIDTH = 30
COLORS = {
  "gas": rl.Color(0, 220, 80, 210),
  "brake": rl.Color(240, 40, 40, 220),
  "coast": rl.Color(40, 130, 255, 190),
}


class RocketFuel:
  def __init__(self):
    self.state = "coast"
    self._req = 0.0

  def _update(self, sm):
    cs = sm['carState']
    cc = sm['carControl']
    if cs.brakePressed:
      self.state = "brake"
      return
    if cs.gasPressed:
      self.state = "gas"
      return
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

  def render(self, rect: rl.Rectangle, sm) -> None:
    if not ui_state.rocket_fuel:
      return
    self._update(sm)
    rl.draw_rectangle(int(rect.x), int(rect.y), WIDTH, int(rect.height), COLORS[self.state])
