#!/usr/bin/env python3
"""
LOCAL PATCH (2026-12-03): offline navigation daemon for the comma 3 (sunnypilot 0.10.3 sync branch).

- Serves the phone page + JSON API on :8082 (LAN / comma hotspot):  /  /api/search  /api/go  /api/stop  /api/status  /api/favorites
- Offline address search: /data/nav/geocoder.sqlite.  Offline routing: valhalla_service (/data/nav), started only while navigating.
- Publishes navInstruction (1 Hz) + navRoute (on each new route) for the UI.  Nothing in controls/planning reads these.
- State survives reboots for 3 h (/data/nav/state.json).
"""
import json, os, sys, threading, time, traceback
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler
from urllib.parse import urlparse, parse_qs

import cereal.messaging as messaging
from openpilot.common.swaglog import cloudlog

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from navcore import Router, Navigator, dist   # noqa: E402
from geocode import Geocoder                  # noqa: E402

NAV_ROOT = "/data/nav"
PORT = 8082
STATE = os.path.join(NAV_ROOT, "state.json")
FAVS = os.path.join(NAV_ROOT, "favorites.json")
WEB = os.path.join(HERE, "web", "index.html")


def load_json(p, default):
  try:
    with open(p) as f:
      return json.load(f)
  except Exception:
    return default


def save_json(p, obj):
  tmp = p + ".tmp"
  with open(tmp, "w") as f:
    json.dump(obj, f)
  os.replace(tmp, p)


class NavDaemon:
  def __init__(self):
    self.lock = threading.Lock()
    self.nav = Navigator(Router(NAV_ROOT))
    self.geo = Geocoder(os.path.join(NAV_ROOT, "geocoder.sqlite")) if os.path.exists(os.path.join(NAV_ROOT, "geocoder.sqlite")) else None
    self.pos, self.heading, self.speed, self.fix_t = None, None, 0.0, 0.0
    self.favs = load_json(FAVS, {"favorites": [], "recent": []})
    st = load_json(STATE, {})
    if st.get("dest") and time.time() - st.get("t", 0) < 3 * 3600:
      self.nav.dest, self.nav.label, self.nav.state = tuple(st["dest"]), st.get("label", ""), "routing"

  # ---------- API ----------
  def search(self, q, lat=None, lon=None):
    if not self.geo:
      return []
    near = (lat, lon) if lat is not None else self.pos
    return self.geo.search(q, near=near, n=10)

  def go(self, lat, lon, label):
    with self.lock:
      self.nav.set_destination((lat, lon), label, self.pos, self.heading)
      save_json(STATE, {"dest": [lat, lon], "label": label, "t": time.time()})
      rec = [r for r in self.favs["recent"] if r.get("label") != label]
      self.favs["recent"] = ([{"label": label, "lat": lat, "lon": lon}] + rec)[:15]
      save_json(FAVS, self.favs)

  def stop(self):
    with self.lock:
      self.nav.cancel()
      save_json(STATE, {})

  def status(self):
    n, p = self.nav, self.nav.prog
    out = dict(state=n.state, error=n.error, label=n.label, dest=n.dest, gps=self.pos is not None and time.monotonic() - self.fix_t < 5,
               pos=self.pos, heading=self.heading, geocoder=self.geo is not None)
    if p:
      out.update(next=p["next"]["text"], to_next_m=round(p["to_next_m"]), remaining_m=round(p["remaining_m"]), eta_s=round(p["eta_s"]))
    return out

  # ---------- cereal ----------
  def run(self):
    sm = messaging.SubMaster(["gpsLocationExternal"])
    pm = messaging.PubMaster(["navInstruction", "navRoute"])
    sent_version, last_pub = -1, 0.0
    while True:
      sm.update(500)
      g = sm["gpsLocationExternal"]
      if sm.updated["gpsLocationExternal"] and g.hasFix and g.horizontalAccuracy < 50:
        self.pos, self.speed, self.fix_t = (g.latitude, g.longitude), g.speed, time.monotonic()
        if g.speed > 2.0 and g.bearingAccuracyDeg < 30:
          self.heading = g.bearingDeg
      now = time.monotonic()
      if now - last_pub < 1.0:
        continue
      last_pub = now
      try:
        with self.lock:
          gps_ok = self.pos is not None and now - self.fix_t < 5
          if gps_ok:
            self.nav.update(self.pos, self.heading, self.speed)
          if self.nav.state == "arrived" and self.nav.dest:
            save_json(STATE, {})
          if self.nav.route is not None and self.nav.route_version != sent_version and self.nav.state in ("navigating", "rerouting"):
            msg = messaging.new_message("navRoute")
            coords = msg.navRoute.init("coordinates", len(self.nav.route.shape))
            for c, (la, lo) in zip(coords, self.nav.route.shape):
              c.latitude, c.longitude = float(la), float(lo)
            pm.send("navRoute", msg)
            sent_version = self.nav.route_version
          self._publish_instruction(pm, gps_ok)
      except Exception:
        cloudlog.exception("navd update failed")

  def _publish_instruction(self, pm, gps_ok):
    msg = messaging.new_message("navInstruction")
    msg.valid = self.nav.state in ("navigating", "rerouting", "arrived") and self.nav.prog is not None
    ni, p = msg.navInstruction, self.nav.prog
    if msg.valid:
      nxt = p["next"]
      ni.maneuverPrimaryText = (nxt["street"] or nxt["text"])[:80]
      ni.maneuverSecondaryText = ("Arrived: " + self.nav.label if self.nav.state == "arrived" else self.nav.label)[:80]
      ni.maneuverDistance = float(p["to_next_m"])
      ni.maneuverType, ni.maneuverModifier = nxt["type"], nxt["modifier"]
      ni.distanceRemaining, ni.timeRemaining = float(p["remaining_m"]), float(p["eta_s"])
      ni.showFull = p["to_next_m"] < 400
      ups = ni.init("allManeuvers", len(p["upcoming"]))
      for u, m in zip(ups, p["upcoming"]):
        u.distance, u.type, u.modifier = float(m["distance"]), m["type"], m["modifier"]
    pm.send("navInstruction", msg)


def make_handler(d: NavDaemon):
  class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
      pass

    def _send(self, code, body, ctype="application/json"):
      b = body if isinstance(body, bytes) else json.dumps(body).encode()
      self.send_response(code)
      self.send_header("Content-Type", ctype)
      self.send_header("Cache-Control", "no-store")
      self.send_header("Content-Length", str(len(b)))
      self.end_headers()
      self.wfile.write(b)

    def do_GET(self):
      u = urlparse(self.path); q = parse_qs(u.query)
      try:
        if u.path in ("/", "/index.html"):
          with open(WEB, "rb") as f:
            return self._send(200, f.read(), "text/html; charset=utf-8")
        if u.path == "/api/status":
          return self._send(200, d.status())
        if u.path == "/api/search":
          lat = float(q["lat"][0]) if "lat" in q else None
          lon = float(q["lon"][0]) if "lon" in q else None
          return self._send(200, d.search(q.get("q", [""])[0][:120], lat, lon))
        if u.path == "/api/favorites":
          return self._send(200, d.favs)
        self._send(404, {"error": "not found"})
      except Exception as e:
        self._send(500, {"error": str(e)[:200]})

    def do_POST(self):
      u = urlparse(self.path)
      try:
        n = int(self.headers.get("Content-Length", 0) or 0)
        body = json.loads(self.rfile.read(min(n, 65536)) or b"{}")
        if u.path == "/api/go":
          threading.Thread(target=d.go, args=(float(body["lat"]), float(body["lon"]), str(body.get("label", ""))[:120]), daemon=True).start()
          return self._send(200, {"ok": True})
        if u.path == "/api/stop":
          d.stop(); return self._send(200, {"ok": True})
        if u.path == "/api/favorites":
          favs = [dict(label=str(f["label"])[:120], lat=float(f["lat"]), lon=float(f["lon"])) for f in body.get("favorites", [])][:50]
          d.favs["favorites"] = favs; save_json(FAVS, d.favs)
          return self._send(200, {"ok": True})
        self._send(404, {"error": "not found"})
      except Exception as e:
        self._send(400, {"error": str(e)[:200]})
  return H


def main():
  os.nice(10)
  d = NavDaemon()
  srv = ThreadingHTTPServer(("0.0.0.0", PORT), make_handler(d))
  srv.daemon_threads = True
  threading.Thread(target=srv.serve_forever, daemon=True).start()
  cloudlog.info(f"navd up on :{PORT}, geocoder={'yes' if d.geo else 'no'}")
  try:
    d.run()
  finally:
    d.nav.router.stop()


if __name__ == "__main__":
  try:
    main()
  except Exception:
    traceback.print_exc()
    raise
