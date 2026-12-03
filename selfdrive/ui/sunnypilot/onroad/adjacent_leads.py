"""
LOCAL PATCH (sickopilot, 2026-12-03): speeds of cars in the lanes next to you (like FrogPilot's adjacent leads).

Display only - nothing here feeds back into driving. Uses the car's raw radar tracks (liveTracks; Toyota TSS2 radar
reports every target it tracks) and the model's lane lines: the nearest moving target between your lane line and one
lane-width beyond it, on each side, gets a small speed badge (red when slower than you).
"""
import time

import numpy as np
import pyray as rl

from openpilot.common.constants import CV
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.ui.sunnypilot.onroad.chevron_metrics import draw_badge, is_slower, true_speed_factor

RADAR_TO_CAMERA = 1.52   # radar dRel is ~1.5 m ahead of the camera/model frame origin (same constant as radard)
MIN_D, MAX_D = 4.0, 90.0  # m
MIN_SPEED = 2.0          # m/s - ignore stationary returns (signs, guardrails, parked cars)
LANE_PROB = 0.3          # need confident own-lane lines to classify sides
HOLD = 0.35              # s - keep a badge through short radar dropouts
BADGE_SCALE = 0.62
CAR_HEIGHT = 1.7         # m


class _Side:
  def __init__(self):
    self.track_id = None
    self.v = 0.0
    self.d = 0.0
    self.y = 0.0
    self.seen = 0.0
    self.red = False
    self.alpha = 0.0


class AdjacentLeads:
  def __init__(self):
    self._sides = {"left": _Side(), "right": _Side()}
    self._last_frame, self._last_frame_t = -1, 0.0

  @staticmethod
  def _lane_y(lane_line, x):
    pts = lane_line.raw_points
    if pts is None or len(pts) < 2:
      return None
    return float(np.interp(x, pts[:, 0], pts[:, 1]))

  def _pick(self, sm, lane_lines, lane_probs, v_ego):
    """Nearest moving radar target per adjacent lane: {side: (track_id, d, y_model, v_abs)}."""
    frame = sm.recv_frame["liveTracks"]
    if frame < ui_state.started_frame:
      return {}  # nothing from this drive yet
    if frame != self._last_frame:
      self._last_frame, self._last_frame_t = frame, time.monotonic()
    elif time.monotonic() - self._last_frame_t > 0.5:
      return {}  # radar feed stopped
    if lane_probs[1] < LANE_PROB or lane_probs[2] < LANE_PROB:
      return {}
    best = {}
    for p in sm["liveTracks"].points:
      if not p.measured or not (MIN_D <= p.dRel <= MAX_D):
        continue
      v_abs = v_ego + p.vRel
      if v_abs < MIN_SPEED:
        continue
      x = p.dRel + RADAR_TO_CAMERA
      l1, l2 = self._lane_y(lane_lines[1], x), self._lane_y(lane_lines[2], x)
      if l1 is None or l2 is None:
        continue
      w = float(np.clip(l2 - l1, 2.8, 4.2))
      y = -p.yRel  # radar yRel is left-positive; model frame is right-positive
      if l1 - 1.1 * w <= y < l1 - 0.3:
        side = "left"
      elif l2 + 0.3 < y <= l2 + 1.1 * w:
        side = "right"
      else:
        continue
      if side not in best or p.dRel < best[side][1]:
        best[side] = (p.trackId, p.dRel, y, v_abs)
    return best

  def draw(self, sm, renderer, rect: rl.Rectangle):
    """renderer = the stock ModelRenderer (for lane lines, path height and the car->screen projection)."""
    now = time.monotonic()
    v_ego = sm["carState"].vEgo
    best = self._pick(sm, renderer._lane_lines, renderer._lane_line_probs, v_ego)
    mult = CV.MS_TO_KPH if ui_state.is_metric else CV.MS_TO_MPH
    unit = "km/h" if ui_state.is_metric else "mph"
    tsf = true_speed_factor()

    for name, side in self._sides.items():
      if name in best:
        tid, d, y, v = best[name]
        if tid != side.track_id:
          side.track_id, side.v = tid, v
        side.v += (v - side.v) * 0.25   # smooth radar speed noise
        side.d, side.y, side.seen = d, y, now
      visible = side.track_id is not None and now - side.seen < HOLD
      side.alpha = min(1.0, side.alpha + 0.15) if visible else max(0.0, side.alpha - 0.1)
      if side.alpha <= 0.0:
        side.track_id = None
        continue

      idx = renderer._get_path_length_idx(renderer._path.raw_points[:, 0], side.d) if len(renderer._path.raw_points) else 0
      z = renderer._path.raw_points[idx, 2] if idx < len(renderer._path.raw_points) else 0.0
      # badge sits just above the car's roof (model frame z points down; ~1.7 m above the road)
      pt = renderer._map_to_screen(side.d, side.y, z + renderer._path_offset_z - CAR_HEIGHT)
      if pt is None:
        pt = renderer._map_to_screen(side.d, side.y, z + renderer._path_offset_z)
      if pt is None:
        continue
      side.red = is_slower(side.v, v_ego, side.red) and v_ego > 1.0
      draw_badge(f"{side.v / tsf * mult:.0f}", unit, pt[0], pt[1] - 10, rect, side.alpha, side.red,
                 scale=BADGE_SCALE, anchor_bottom=True)
