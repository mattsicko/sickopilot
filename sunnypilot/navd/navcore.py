"""
Navigation core (no openpilot deps, pure stdlib) — routing via a local valhalla_service, progress tracking, rerouting.
Used by navd.py on the comma; testable anywhere valhalla_service + tiles exist.
"""
import json, math, os, subprocess, time, urllib.request

EARTH = 6371000.0


def decode_polyline6(s):
  pts, i, lat, lon = [], 0, 0, 0
  while i < len(s):
    for which in (0, 1):
      shift = res = 0
      while True:
        b = ord(s[i]) - 63; i += 1
        res |= (b & 0x1f) << shift; shift += 5
        if b < 0x20:
          break
      d = ~(res >> 1) if res & 1 else res >> 1
      if which == 0:
        lat += d
      else:
        lon += d
    pts.append((lat / 1e6, lon / 1e6))
  return pts


def dist(a, b):
  la1, lo1, la2, lo2 = map(math.radians, (a[0], a[1], b[0], b[1]))
  x = (lo2 - lo1) * math.cos((la1 + la2) / 2)
  return EARTH * math.hypot(la2 - la1, x)


def bearing(a, b):
  la1, la2 = math.radians(a[0]), math.radians(b[0])
  dl = math.radians(b[1] - a[1])
  y = math.sin(dl) * math.cos(la2)
  x = math.cos(la1) * math.sin(la2) - math.sin(la1) * math.cos(la2) * math.cos(dl)
  return (math.degrees(math.atan2(y, x)) + 360) % 360


def project(p, a, b):
  """distance (m) from p to segment ab, fraction t along ab (local flat approx)"""
  k = math.cos(math.radians(p[0]))
  ax, ay = (a[1] - p[1]) * k, a[0] - p[0]
  bx, by = (b[1] - p[1]) * k, b[0] - p[0]
  dx, dy = bx - ax, by - ay
  L2 = dx * dx + dy * dy
  t = 0.0 if L2 == 0 else max(0.0, min(1.0, -(ax * dx + ay * dy) / L2))
  cx, cy = ax + t * dx, ay + t * dy
  return math.radians(math.hypot(cx, cy)) * EARTH, t


# valhalla maneuver type -> (openpilot-style maneuverType, modifier)
VTYPE = {
  0: ("none", ""), 1: ("depart", ""), 2: ("depart", "right"), 3: ("depart", "left"), 4: ("arrive", ""), 5: ("arrive", "right"),
  6: ("arrive", "left"), 7: ("new name", "straight"), 8: ("continue", "straight"), 9: ("turn", "slight right"), 10: ("turn", "right"),
  11: ("turn", "sharp right"), 12: ("turn", "uturn"), 13: ("turn", "uturn"), 14: ("turn", "sharp left"), 15: ("turn", "left"),
  16: ("turn", "slight left"), 17: ("continue", "straight"), 18: ("on ramp", "right"), 19: ("on ramp", "left"), 20: ("off ramp", "right"),
  21: ("off ramp", "left"), 22: ("fork", "straight"), 23: ("fork", "right"), 24: ("fork", "left"), 25: ("merge", "straight"),
  26: ("rotary", ""), 27: ("exit rotary", ""), 28: ("ferry", ""), 29: ("ferry", ""), 37: ("merge", "right"), 38: ("merge", "left"),
}


class Router:
  """Owns a valhalla_service process (started on demand, low priority, localhost only)."""

  def __init__(self, root="/data/nav", port=8002):
    self.root, self.port, self.proc = root, port, None
    self.bin = os.path.join(root, "root/usr/local/bin/valhalla_service")
    self.cfg = os.path.join(root, "valhalla.json")

  def running(self):
    return self.proc is not None and self.proc.poll() is None

  def start(self, timeout=30):
    if self.running():
      return True
    env = dict(os.environ, LD_LIBRARY_PATH=os.path.join(self.root, "root/lib"))
    self.proc = subprocess.Popen(["nice", "-n", "19", self.bin, self.cfg, "1"], env=env,
                                 stdout=subprocess.DEVNULL, stderr=open(os.path.join(self.root, "valhalla.log"), "ab"))
    t0 = time.time()
    while time.time() - t0 < timeout:
      try:
        urllib.request.urlopen(f"http://127.0.0.1:{self.port}/status", timeout=1).read()
        return True
      except Exception:
        if not self.running():
          return False
        time.sleep(0.3)
    return False

  def stop(self):
    if self.running():
      self.proc.terminate()
      try:
        self.proc.wait(5)
      except Exception:
        self.proc.kill()
    self.proc = None

  def route(self, start, dest, heading=None, units="miles"):
    if not self.start():
      raise RuntimeError("valhalla_service failed to start")
    loc0 = {"lat": start[0], "lon": start[1]}
    if heading is not None:
      loc0.update(heading=int(heading) % 360, heading_tolerance=60)
    req = {"locations": [loc0, {"lat": dest[0], "lon": dest[1]}], "costing": "auto", "units": units,
           "directions_options": {"units": units, "language": "en-US"}}
    r = urllib.request.urlopen(urllib.request.Request(f"http://127.0.0.1:{self.port}/route", json.dumps(req).encode(),
                                                      {"Content-Type": "application/json"}), timeout=30)
    trip = json.loads(r.read())["trip"]
    leg = trip["legs"][0]
    shape = decode_polyline6(leg["shape"])
    mans = []
    for m in leg["maneuvers"]:
      t, mod = VTYPE.get(m["type"], ("turn", ""))
      mans.append(dict(type=t, modifier=mod, text=m.get("instruction", ""), verbal=m.get("verbal_pre_transition_instruction", ""),
                       street=", ".join(m.get("street_names", []) or m.get("begin_street_names", []) or []),
                       begin=m["begin_shape_index"], time=m.get("time", 0.0), vtype=m["type"]))
    return Route(shape, mans, trip["summary"])


class Route:
  def __init__(self, shape, maneuvers, summary):
    self.shape, self.maneuvers, self.summary = shape, maneuvers, summary
    self.cum = [0.0]
    for a, b in zip(shape, shape[1:]):
      self.cum.append(self.cum[-1] + dist(a, b))
    self.length = self.cum[-1]
    self.total_time = float(summary.get("time", 0.0))
    self.idx = 0          # last snapped segment index (monotonic-ish)

  def snap(self, p, window=400):
    """nearest segment, searching a window around the last index (fast + avoids snapping to the return leg of loops)"""
    lo, hi = max(0, self.idx - 20), min(len(self.shape) - 1, self.idx + window)
    best = (1e18, self.idx, 0.0)
    for i in range(lo, hi):
      d, t = project(p, self.shape[i], self.shape[i + 1])
      if d < best[0]:
        best = (d, i, t)
    if best[0] > 200:   # lost: full scan
      for i in range(len(self.shape) - 1):
        d, t = project(p, self.shape[i], self.shape[i + 1])
        if d < best[0]:
          best = (d, i, t)
    d, i, t = best
    self.idx = i
    along = self.cum[i] + t * (self.cum[i + 1] - self.cum[i])
    return d, along, i

  def progress(self, p):
    off, along, i = self.snap(p)
    nxt = next((m for m in self.maneuvers if m["begin"] > i), self.maneuvers[-1])
    k = self.maneuvers.index(nxt)
    to_man = max(0.0, self.cum[min(nxt["begin"], len(self.cum) - 1)] - along)
    remaining = max(0.0, self.length - along)
    eta = self.total_time * (remaining / self.length) if self.length > 0 else 0.0
    upcoming = [dict(distance=max(0.0, self.cum[min(m["begin"], len(self.cum) - 1)] - along), type=m["type"], modifier=m["modifier"])
                for m in self.maneuvers[k:k + 5]]
    seg_bearing = bearing(self.shape[i], self.shape[min(i + 1, len(self.shape) - 1)])
    return dict(off_route_m=off, along_m=along, remaining_m=remaining, eta_s=eta, next=nxt, next_index=k, to_next_m=to_man,
                upcoming=upcoming, route_bearing=seg_bearing,
                current_street=(self.maneuvers[k - 1]["street"] if k > 0 else self.maneuvers[0]["street"]))


class Navigator:
  """State machine: idle -> routing -> navigating -> (rerouting) -> arrived/idle."""
  OFF_ROUTE_M, OFF_ROUTE_N, REROUTE_MIN_S, ARRIVE_M = 45.0, 3, 12.0, 30.0

  def __init__(self, router):
    self.router, self.route, self.dest, self.label = router, None, None, ""
    self.state, self.error, self.off_count, self.last_route_t, self.prog = "idle", "", 0, 0.0, None
    self.route_version = 0

  def set_destination(self, dest, label, pos, heading=None):
    self.dest, self.label, self.state, self.error = dest, label, "routing", ""
    if pos is not None:
      self._do_route(pos, heading)

  def cancel(self):
    self.route = self.dest = self.prog = None
    self.label, self.state = "", "idle"
    self.router.stop()

  def _do_route(self, pos, heading):
    try:
      self.route = self.router.route(pos, self.dest, heading)
      self.route_version += 1
      self.state, self.error, self.off_count = "navigating", "", 0
    except Exception as e:
      self.state, self.error = "error", str(e)[:200]
    self.last_route_t = time.monotonic()

  def update(self, pos, heading=None, speed=0.0):
    """call ~1-2 Hz with a GPS fix"""
    if self.dest is None or pos is None:
      return
    if self.route is None:
      if time.monotonic() - self.last_route_t > self.REROUTE_MIN_S:
        self._do_route(pos, heading)
      return
    self.prog = self.route.progress(pos)
    if self.prog["remaining_m"] < self.ARRIVE_M or (dist(pos, self.dest) < self.ARRIVE_M):
      self.state = "arrived"
      self.router.stop()
      return
    if self.prog["off_route_m"] > self.OFF_ROUTE_M and speed > 2.0:
      self.off_count += 1
    else:
      self.off_count = 0
    if self.off_count >= self.OFF_ROUTE_N and time.monotonic() - self.last_route_t > self.REROUTE_MIN_S:
      self.state = "rerouting"
      self._do_route(pos, heading)
