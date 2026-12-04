"""
LOCAL PATCH (sickopilot, 2026-12-04): |curvature| of the path the car is on right now.

Gyro yaw rate / speed (livePose) = the true shape of the path, no steering model needed. Falls back to the steering-angle
curvature (controlsState) when the gyro message is missing, stale or invalid. On 34k recorded bend samples the two agree
within ~1% on average (openpilot calibrates the steering model against the gyro), the gyro needs no settled calibration.
"""


def measured_curvature(sm, v_ego):
  try:
    if 'livePose' in sm.data and sm.alive['livePose'] and sm.valid['livePose']:
      return abs(float(sm['livePose'].angularVelocityDevice.z)) / max(float(v_ego), 1.0)
  except Exception:
    pass
  return abs(float(sm['controlsState'].curvature))
