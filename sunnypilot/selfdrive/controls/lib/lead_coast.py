"""
LOCAL PATCH (sickopilot, 2026-12-10): Matt's Smooth Braking Tune v2 - coast first, brake only when needed.

Matt: "whenever it detects a change in the lead car (catching up from behind, a car changing into my lane), quickly
work out where it is; if it is at a safe distance/speed, coast as much as possible or brake gently until I reach the
follow distance. Don't brake at all if it doesn't need to."

Why the stock planner brakes early: while closing it wants the gap  t_follow*v + v^2/5 - v_lead^2/5 + 6 m  (it plans as
if both cars might brake hard together), e.g. 108 m at 65 -> 52 mph, though once speeds match it settles at
t_follow*v_lead + 6 m (~35 m). The first version of this tune still borrowed a share of stock braking within 12 s
of the car and switched between its own curve and stock (lurches). This one plans against the STEADY gap, the gap
stock itself settles at, so there is nothing to fight over at the hand-back:

  closing c = v_ego - v_lead,  room r = distance - (t_follow*v_lead + STOP_M)
  needed  = c^2 / (2 r)  (+ half of the lead's own braking)      = the gentlest constant slowdown that arrives there
  - needed < START_NEED: nothing to do yet -> don't accelerate toward it, hold speed (no lift, no brakes)
  - otherwise command -needed: below COAST that is only a lift off the gas (eased off up to COAST_MARGIN x needed, still
    no brakes, so a lead that slows a little later needs no braking); brakes only once coasting can't do it
  - the plan is re-made every cycle, so a closing that keeps changing is followed; onset/release jerk limited
Safety (stock planner, full strength, no smoothing - and never gentler than stock there):
  time to reach the car < TTC_STOCK, inside STOCK_ROOM_FRAC of the steady gap while still closing, the lead braking
  harder than A_LEAD_DANGER, or needed > A_NEEDED_MAX.
A faster car cutting in close: no braking unless it is within CUTIN_MIN_FRAC of the steady gap - the gap opens by itself.
A lead coming to a stop: planned for where it will stop (as v1's smooth stop).
Hands back to stock (blended) once speeds match near the gap.
"""
import numpy as np

STOP_M = 6.0              # = stock STOP_DISTANCE: steady gap = t_follow * v_lead + STOP_M
START_NEED = 0.12         # m/s^2: below this just hold speed (stop accelerating toward the car)
COAST_MARGIN = 1.5        # while coasting suffices, ease off up to this x needed (sims: less braking later, 336 approaches)
COAST = -0.35             # m/s^2: what a lift off the gas gives (no brake lights above this)
TTC_STOCK = 3.0           # s
STOCK_ROOM_FRAC = 0.5     # inside half the steady gap and still closing -> stock
CUTIN_MIN_FRAC = 0.4      # faster car cutting in: brake only if closer than this share of the steady gap
A_LEAD_DANGER = -2.0      # m/s^2
A_NEEDED_MAX = 2.5        # m/s^2
JERK_ON = 0.6             # m/s^3 building braking (gentle onset)
JERK_ON_FAST = 2.0        # m/s^3 when the plan needs much more than we give
JERK_OFF = 0.8            # m/s^3 releasing
MIN_CLOSING = 0.3         # m/s
DONE_CLOSING = 0.3        # m/s: closing below this near the gap -> hand back to stock
BLEND_S = 1.5             # s to blend into stock at the hand-back
LEAD_PRED_S = 1.5         # s: a braking lead is assumed to keep braking this long (its speed then), not mirrored
ENTRY_ROOM = 8.0          # m beyond the steady gap needed to take over (closer = normal following -> stock planner)
EXIT_ROOM = 3.0           # m: this close to the gap the stock planner takes over again (blended)
STOP_LEAD_V = 7.0         # lead coming to a stop (v1 rule)
STOP_LEAD_A = -0.3
STOP_LEAD_SLOW = 2.0
STOP_LEAD_B = 1.0
STOP_F = 1.05


class LeadApproach:
  """same interface as lead_approach.LeadApproach: update(a_stock, v_ego, lead, t_follow) -> accel to use."""
  def __init__(self, dt=0.05):
    self.dt = dt
    self.active = False
    self.reason = "off"
    self.a_out = 0.0
    self.needed = 0.0
    self._blend = 0.0     # 1 = fully ours, ramps to 0 at the hand-back
    self._planning = False   # slowing toward the gap (vs just holding speed)
    self._released = False   # handed back at the gap: stays with stock until the gap opens past ENTRY_ROOM again

  def _to_stock(self, a_stock, reason, hard=False):
    """hard: stock right away. Otherwise blend from our value into stock over BLEND_S (release jerk limited)."""
    self.reason = reason
    self._planning = False
    if hard or self._blend <= 0.0:
      self._blend, self.active = 0.0, False
      self.a_out = float(a_stock)
      return self.a_out
    self._blend = max(0.0, self._blend - self.dt / BLEND_S)
    out = self._blend * self.a_out + (1.0 - self._blend) * a_stock
    self.a_out = float(min(out, self.a_out + JERK_OFF * self.dt))
    self.active = self._blend > 0.0
    return self.a_out

  def update(self, a_stock, v_ego, lead, t_follow, a_coast=COAST):
    if not lead.status:
      self._released = False
      return self._to_stock(a_stock, "no lead")
    v_lead = max(lead.vLead, 0.0)
    closing = v_ego - v_lead
    gap = t_follow * v_lead + STOP_M
    room = lead.dRel - gap
    ttc = lead.dRel / closing if closing > 0.1 else 99.0
    a_lead = min(lead.aLeadK, 0.0)
    stopping = (v_lead < STOP_LEAD_V or v_lead < 0.5 * v_ego) and (lead.aLeadK < STOP_LEAD_A or v_lead < STOP_LEAD_SLOW)

    # danger: stock, full strength
    if ttc < TTC_STOCK or lead.aLeadK < A_LEAD_DANGER and not stopping or \
       (closing > MIN_CLOSING and lead.dRel < STOCK_ROOM_FRAC * gap):
      return self._to_stock(min(a_stock, self.a_out) if self.active else a_stock, "stock (danger)", hard=True)

    if closing <= MIN_CLOSING:
      if lead.dRel < CUTIN_MIN_FRAC * gap:
        return self._to_stock(a_stock, "stock (very close)", hard=True)
      # not closing (incl. a faster car cut in): never brake for it; stock may still accelerate up to the gap
      if lead.dRel < gap and a_stock < a_coast and closing < -MIN_CLOSING:
        self.active, self._blend, self.reason = True, 1.0, "coast (opening)"
        self.a_out = float(np.clip(max(a_stock, a_coast), self.a_out - JERK_ON_FAST * self.dt, self.a_out + JERK_OFF * self.dt))
        return self.a_out
      return self._to_stock(a_stock, "matched" if abs(room) < 8 else "not closing")

    if stopping:
      b = max(-lead.aLeadK, STOP_LEAD_B)
      r_stop = lead.dRel + v_lead ** 2 / (2.0 * b) - STOP_M - 4.0
      needed = STOP_F * v_ego ** 2 / (2.0 * max(r_stop, 0.5))
    else:
      closing_p = v_ego - max(v_lead + LEAD_PRED_S * a_lead, 0.0)   # vs the lead's speed if it keeps braking a bit
      needed = closing_p ** 2 / (2.0 * max(room, 0.5))
    self.needed = needed
    # only the catching-up phase is ours: normal following around the gap stays with the stock planner
    if not self.active and room < ENTRY_ROOM and not stopping:
      return self._to_stock(a_stock, "following")
    if room >= ENTRY_ROOM:
      self._released = False
    if (self.active and room < EXIT_ROOM or self._released) and not stopping:
      self._released = True
      return self._to_stock(a_stock, "at gap")
    if needed > A_NEEDED_MAX:
      return self._to_stock(min(a_stock, self.a_out) if self.active else a_stock, "stock (needs > max)", hard=True)

    if needed >= START_NEED:
      self._planning = True
    elif needed < 0.5 * START_NEED:
      self._planning = False
    if not self._planning:
      if needed < 0.5 * START_NEED:   # far / barely closing: normal cruise (stock may speed up toward set speed)
        return self._to_stock(a_stock, "far")
      # a slowdown is coming: hold speed - no lift, no brakes, but don't accelerate toward the car
      target, self.reason = min(max(a_stock, 0.0), 0.0), "hold"
    else:
      # the gentlest constant slowdown that arrives at the gap with matched speed (re-planned every cycle)
      target = -needed
      if needed < -a_coast:   # coasting is enough: ease off a bit more than strictly needed (still no brakes) - margin
        target = -min(needed * COAST_MARGIN, -a_coast * 0.9)
      self.reason = "smooth stop" if stopping else ("coast" if target >= a_coast else "gentle brake")
    jerk_on = JERK_ON_FAST if target < self.a_out - 0.5 else JERK_ON
    out = float(np.clip(target, self.a_out - jerk_on * self.dt, self.a_out + JERK_OFF * self.dt))
    self.a_out = out
    self.active, self._blend = True, 1.0
    return self.a_out
