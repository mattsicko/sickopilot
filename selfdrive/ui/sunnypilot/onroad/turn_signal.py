"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

LOCAL PATCH (sickopilot, 2026-12-03): ported from sunnypilot v2026.002.004.
LOCAL PATCH (sickopilot, 2026-12-04):
  - blinker: crisp on/off flash at the car's rate, lit the moment the stalk goes on (the comma only sees the stalk,
    not the lamp itself - no lamp bit on the buses it's wired to - so it starts in step and stays close)
  - blind spot: bigger icon on a red badge + red glow down that side of the screen; flashes fast when you signal
    toward an occupied lane
"""
import pyray as rl
import time
from dataclasses import dataclass

from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.ui.mici.onroad.alert_renderer import IconSide
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.widgets import Widget

BLINK_PERIOD = 0.70     # s per on+off cycle (Toyota ~85 flashes/min); lamp is lit for the first half
DANGER_PERIOD = 0.30    # blind spot occupied + blinker toward it
BS_SCALE = 1.5
BS_RED = (235, 35, 35)
EDGE_W = 110


@dataclass(frozen=True)
class TurnSignalConfig:
  left_x: int = 230
  left_y: int = 190
  right_x: int = 230
  right_y: int = 190
  size: int = 230


class TurnSignalWidget(Widget):
  def __init__(self, direction: IconSide):
    super().__init__()
    self._direction = direction
    self._active = False
    self._type = 'signal'

    self._t_on = 0.0
    self.danger = False

    self._signal_texture = gui_app.texture('icons_mici/onroad/turn_signal_left.png', 120, 109, flip_x=(direction == IconSide.right))
    self._blind_spot_texture = gui_app.texture('icons_mici/onroad/blind_spot_left.png', 120, 109, flip_x=(direction == IconSide.right))
    self._texture = self._signal_texture

  def _render(self, _):
    if not self._active:
      return

    phase = (time.monotonic() - self._t_on)
    if self._type == 'signal':
      lit = (phase % BLINK_PERIOD) < BLINK_PERIOD / 2
      if lit and self._signal_texture:
        tex = self._signal_texture
        rl.draw_texture_ex(tex, rl.Vector2(self._rect.x + (self._rect.width - tex.width) / 2,
                                           self._rect.y + (self._rect.height - tex.height) / 2), 0.0, 1.0, rl.WHITE)
      return

    # blind spot: red badge with a big icon; solid, or fast flashing when signalling toward it
    lit = (phase % DANGER_PERIOD) < DANGER_PERIOD / 2 if self.danger else True
    tex = self._blind_spot_texture
    w, h = tex.width * BS_SCALE, tex.height * BS_SCALE
    cx, cy = self._rect.x + self._rect.width / 2, self._rect.y + self._rect.height / 2
    pad = 22
    badge = rl.Rectangle(cx - w / 2 - pad, cy - h / 2 - pad, w + 2 * pad, h + 2 * pad)
    rl.draw_rectangle_rounded(badge, 0.3, 10, rl.Color(15, 15, 15, 235))
    rl.draw_rectangle_rounded_lines_ex(badge, 0.3, 10, 10, rl.Color(*BS_RED, 255 if lit else 80))
    rl.draw_texture_ex(tex, rl.Vector2(cx - w / 2, cy - h / 2), 0.0, BS_SCALE, rl.Color(255, 255, 255, 255 if lit else 120))

  def activate(self, _type: str = 'signal'):
    if not self._active or self._type != _type:
      self._t_on = time.monotonic()
    self._active = True
    self._type = _type

  def deactivate(self):
    self._active = False
    self.danger = False


class TurnSignalController:
  def __init__(self):
    self._config = TurnSignalConfig()
    self._left_signal = TurnSignalWidget(direction=IconSide.left)
    self._right_signal = TurnSignalWidget(direction=IconSide.right)

  @staticmethod
  def _update_signal(signal, blindspot, blinker):
    if ui_state.blindspot and blindspot:
      signal.activate('blind_spot')
      signal.danger = bool(blinker)
    elif ui_state.turn_signals and blinker:
      signal.activate('signal')
    else:
      signal.deactivate()

  def update(self):
    CS = ui_state.sm['carState']

    self._update_signal(self._left_signal, CS.leftBlindspot, CS.leftBlinker)
    self._update_signal(self._right_signal, CS.rightBlindspot, CS.rightBlinker)

  def render(self, rect: rl.Rectangle):
    if not ui_state.turn_signals and not ui_state.blindspot:
      return

    # red glow down the side of the screen where the blind spot is occupied (inside the gas/brake strip)
    inner = 30 if ui_state.rocket_fuel else 0
    for sig, left in ((self._left_signal, True), (self._right_signal, False)):
      if sig._active and sig._type == 'blind_spot':
        lit = (time.monotonic() - sig._t_on) % DANGER_PERIOD < DANGER_PERIOD / 2 if sig.danger else True
        a = 200 if lit else 70
        solid, clear = rl.Color(*BS_RED, a), rl.Color(*BS_RED, 0)
        if left:
          rl.draw_rectangle_gradient_h(int(rect.x + inner), int(rect.y), EDGE_W, int(rect.height), solid, clear)
        else:
          rl.draw_rectangle_gradient_h(int(rect.x + rect.width - EDGE_W), int(rect.y), EDGE_W, int(rect.height), clear, solid)

    x = rect.x + rect.width / 2

    left_x = x - self._config.left_x - self._config.size
    left_y = rect.y + self._config.left_y

    right_x = x + self._config.right_x
    right_y = rect.y + self._config.right_y

    if self._left_signal._active:
      self._left_signal.render(rl.Rectangle(left_x, left_y, self._config.size, self._config.size))

    if self._right_signal._active:
      self._right_signal.render(rl.Rectangle(right_x, right_y, self._config.size, self._config.size))

  @property
  def config(self) -> TurnSignalConfig:
    return self._config

  @config.setter
  def config(self, new_config: TurnSignalConfig):
    self._config = new_config
