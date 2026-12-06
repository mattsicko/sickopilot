"""
LOCAL PATCH (sickopilot, 2026-12-04): Matt's Smooth Braking Tune - smooth approach to a slower car ahead.

Stock openpilot plans the gap to a slower car as if both cars might brake hard together, so at highway speed it
wants ~120 m when closing fast and brakes firmly (-1 to -1.5 m/s^2) the moment the car is "too close" - often with
15+ s still to go. This shaper replaces that with a smooth curve toward the normal following gap:

  needed  = closing_speed^2 / (2 * room)      room = distance - normal following gap (time gap x lead speed + 6 m)
  braking = needed x f(time to reach the car)  f ~ 0.75 far away (ease in early) .. 1.2 near (firm up)

Braking less than "needed" while far away makes "needed" grow as the gap shrinks, so it eases in from far and firms
up as you get closer (roughly exponential), finishing with matched speeds at the normal gap. Onset is jerk limited.

Safety: hands control straight back to the stock planner (full braking, no smoothing) whenever:
  time to reach the car < 4 s, already inside the following gap (+5 m) - e.g. a cut-in -, the car ahead is braking
  harder than 1.5 m/s^2, or the needed braking exceeds 2.0 m/s^2. Once no longer closing it eases back to the stock
  planner without a step.
"""
import numpy as np

STOP_M = 6.0
EXTRA_M = 4.0
TTC_DANGER = 4.0
A_LEAD_DANGER = -1.5
A_NEEDED_MAX = 2.0
F_TTC = ([6.0, 10.0, 20.0], [1.2, 1.05, 0.75])
JERK_ON = 0.8       # m/s^3: how fast braking may build up while shaping
JERK_OFF = 1.5      # m/s^3: how fast it may release
MIN_CLOSING = 0.4   # m/s
STOCK_SHARE = ([5.0, 12.0], [0.85, 0.0])   # min share of stock braking vs time to reach the car
BLEND_TTC = 2.5     # s above TTC_DANGER over which control blends into stock
BLEND_A = 0.6       # m/s^2 below A_NEEDED_MAX
BLEND_ROOM = 10.0   # m above the 5 m room limit
# LOCAL PATCH (2026-12-06, drive be flag 2: car ahead slowing 16 mph -> stopped at an intersection, 32 mph approach):
# a braking lead (aLeadK < -1.5) handed straight to stock, which braked lightly to 72 m, then -2.25 for 2.5 s and left
# the car crawling 25-30 m back. A lead that is coming to a stop is now planned for where it will stop:
#   stop point = distance + lead_speed^2 / (2 x max(its braking, STOP_LEAD_B))   (assumes at least STOP_LEAD_B braking:
#   a lead braking gently is assumed to stop sooner than it will, one braking hard is taken at its own rate)
#   needed     = own_speed^2 / (2 x (stop point - stop gap))  -> one steady stop instead of a late, hard one
# Only for slow leads (< STOP_LEAD_V or < half our speed) that are braking or nearly stopped; the other hand-backs
# (time to reach < 4 s, inside the gap, needed > 2.0) still apply, and the stock-share floor still applies.
STOP_LEAD_V = 7.0     # m/s (~16 mph)
STOP_LEAD_A = -0.3    # m/s^2: lead counts as stopping when braking at least this hard (or below STOP_LEAD_SLOW)
STOP_LEAD_SLOW = 2.0  # m/s
STOP_LEAD_B = 1.0     # m/s^2: minimum braking assumed for a stopping lead
STOP_F = 1.05         # steady: a hair more than needed


class LeadApproach:
  def __init__(self, dt=0.05):
    self.dt = dt
    self.active = False
    self.reason = "off"
    self.a_out = 0.0
    self.needed = 0.0

  def update(self, a_stock, v_ego, lead, t_follow):
    """lead: object with status, dRel, vRel, vLead, aLeadK. returns the acceleration to use."""
    was = self.active
    self.active = False
    if not lead.status:
      self.reason = "no lead"
      return self._handoff(a_stock, was)
    closing = -lead.vRel
    if closing < MIN_CLOSING:
      self.reason = "not closing"
      return self._handoff(a_stock, was)
    v_lead = max(lead.vLead, 0.0)
    gap = t_follow * v_lead + STOP_M + EXTRA_M
    room = lead.dRel - gap
    ttc = lead.dRel / closing
    stopping = (v_lead < STOP_LEAD_V or v_lead < 0.5 * v_ego) and (lead.aLeadK < STOP_LEAD_A or v_lead < STOP_LEAD_SLOW)
    if stopping:
      b = max(-lead.aLeadK, STOP_LEAD_B)
      room = lead.dRel + v_lead ** 2 / (2.0 * b) - (STOP_M + EXTRA_M)
      needed = v_ego ** 2 / (2.0 * max(room, 0.5))
    else:
      needed = closing ** 2 / (2.0 * max(room, 0.5)) + max(-lead.aLeadK, 0.0) * 0.5
    self.needed = needed
    if room <= 5.0 or ttc < TTC_DANGER or (lead.aLeadK < A_LEAD_DANGER and not stopping) or needed > A_NEEDED_MAX:
      self.reason = "stock (close / fast closing)"
      return self._handoff(a_stock, was, hard=True)
    f = STOP_F if stopping else float(np.interp(ttc, *F_TTC))
    target = -needed * f
    if a_stock > target and a_stock > 0.0 and needed < 0.1:
      target = 0.0      # barely closing and far: just don't accelerate toward it
    # getting close to a handoff (time to reach < 6.5 s, needed > 1.4, little room left): blend into the stock
    # planner's braking so there's no step when it takes over
    w = min(np.clip((ttc - TTC_DANGER) / BLEND_TTC, 0, 1), np.clip((A_NEEDED_MAX - needed) / BLEND_A, 0, 1),
            np.clip((room - 5.0) / BLEND_ROOM, 0, 1))
    if a_stock < target:
      target = w * target + (1 - w) * a_stock
    jerk_on = JERK_ON + (1 - w) * 4.0
    # jerk-limited
    lo = self.a_out - jerk_on * self.dt
    hi = self.a_out + JERK_OFF * self.dt
    # self.a_out is the last value we returned, so switching on continues smoothly from it - except when stock is
    # already braking (a car appeared suddenly): then start at the gentler of stock and our curve, never at zero
    if not was:
      self.a_out = min(self.a_out, max(target, a_stock))
    out = float(np.clip(target, lo, hi))
    # when time is short, never be much gentler than stock (a car that appears suddenly gets braking right away)
    if a_stock < 0:
      out = min(out, a_stock * float(np.interp(ttc, *STOCK_SHARE)))
    self.a_out = out
    self.active = True
    self.reason = "smooth stop" if stopping else "smooth approach"
    return self.a_out

  def _handoff(self, a_stock, was, hard=False):
    if was and not hard:
      # ease from our value back to stock (release side jerk-limited) so there's no step
      hi = self.a_out + JERK_OFF * self.dt
      self.a_out = float(min(a_stock, hi)) if a_stock > self.a_out else float(a_stock)
      self.active = self.a_out != a_stock
      return self.a_out
    self.a_out = float(a_stock)
    return self.a_out
