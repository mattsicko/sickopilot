"""
LOCAL PATCH (2026-12-03): Navigation settings panel (was an empty stub on this branch).
On-screen destination search (car stopped), favorites/recent, stop navigation, phone-page address.
Talks to navd on http://127.0.0.1:8082 from background threads so the UI never blocks.
"""
import json, os, subprocess, threading, time, urllib.parse, urllib.request

from openpilot.common.params import Params
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.sunnypilot.widgets.input_dialog import InputDialogSP
from openpilot.system.ui.widgets import Widget, DialogResult
from openpilot.system.ui.widgets.list_view import button_item, text_item
from openpilot.system.ui.widgets.scroller_tici import Scroller

from openpilot.selfdrive.ui.sunnypilot.onroad.nav_map import _ascii, FLAG_MAP
from openpilot.system.ui.sunnypilot.widgets.list_view import toggle_item_sp

API = "http://127.0.0.1:8082"
N_RESULTS, N_FAV, N_RECENT = 8, 8, 8


def _http(path, body=None, timeout=4):
  req = urllib.request.Request(API + path, json.dumps(body).encode() if body is not None else None,
                               {"Content-Type": "application/json"} if body is not None else {})
  return json.loads(urllib.request.urlopen(req, timeout=timeout).read())


def _fmt_mi(m):
  return f"{m / 1609.34:.1f} mi" if m >= 160 else f"{int(m * 3.281)} ft"


class NavigationLayout(Widget):
  def __init__(self):
    super().__init__()
    self._params = Params()
    self._status: dict = {}
    self._results: list = []
    self._favs: dict = {"favorites": [], "recent": []}
    self._msg = ""
    self._ip = ""
    self._last_poll = 0.0
    self._busy = False
    self._search_on_show = False      # magnifier button: open the keyboard when the page appears
    self._close_after_go = False      # opened from the driving screen: go back once a destination is picked
    self._close_pending = False
    self.request_close = None         # set by MainLayout (closes settings, back to driving/home)
    self._scroller = Scroller(self._initialize_items(), line_separator=True, spacing=0)

  # ---------- items ----------
  def _initialize_items(self):
    stopped = lambda: ui_state.is_offroad() or ui_state.sm["carState"].vEgo < 0.5
    items = [
      text_item(lambda: self._status_title(), lambda: self._status_value()),
      button_item("Search Destination", "SEARCH", "Type an address, business or town (car must be stopped). "
                  "Results come from the offline Northeast map.", callback=self._on_search, enabled=stopped),
      button_item("Stop Navigation", "STOP", callback=lambda: self._bg(lambda: _http("/api/stop", {})),
                  enabled=lambda: self._status.get("state") in ("routing", "navigating", "rerouting", "arrived", "error")),
      toggle_item_sp("Show Map While Navigating", "Split the driving screen (camera left, map right) while a route is active.",
                     initial_state=os.path.exists(FLAG_MAP), callback=self._set_map_flag),
      text_item("Phone page", lambda: f"http://{self._ip}:8082" if self._ip else "-",
                "Open this on your phone (same Wi-Fi or the comma hotspot) to search and send destinations."),
    ]
    self._msg_item = text_item(lambda: self._msg, "")
    self._msg_item.set_visible(lambda: bool(self._msg))
    items.append(self._msg_item)
    for lst, n, title in (("results", N_RESULTS, None), ("favorites", N_FAV, "Favorite: "), ("recent", N_RECENT, "Recent: ")):
      for i in range(n):
        it = button_item(lambda l=lst, i=i, t=title: _ascii((t or "") + self._entry(l, i).get("label", "")), "GO",
                         callback=lambda l=lst, i=i: self._go(self._entry(l, i)), enabled=stopped)
        it.set_visible(lambda l=lst, i=i: bool(self._entry(l, i)))
        items.append(it)
    return items

  @staticmethod
  def _set_map_flag(state):
    try:
      if state:
        open(FLAG_MAP, "a").close()
      elif os.path.exists(FLAG_MAP):
        os.remove(FLAG_MAP)
    except OSError:
      pass

  def _entry(self, lst, i):
    src = self._results if lst == "results" else self._favs.get(lst, [])
    return src[i] if i < len(src) else {}

  def _status_title(self):
    st = self._status.get("state")
    if not self._status:
      return "Navigation service not running"
    if st in ("navigating", "rerouting"):
      return _ascii(f"Navigating to {self._status.get('label', '')}")
    if st == "routing":
      return _ascii(f"Routing to {self._status.get('label', '')}...")
    if st == "arrived":
      return _ascii(f"Arrived: {self._status.get('label', '')}")
    if st == "error":
      return "Couldn't route: " + self._status.get("error", "")[:60]
    return "Not navigating"

  def _status_value(self):
    s = self._status
    if s.get("state") in ("navigating", "rerouting") and "remaining_m" in s:
      return f"{_fmt_mi(s['remaining_m'])}, {int(s.get('eta_s', 0) // 60)} min"
    return "" if s.get("gps", True) else "no GPS"

  # ---------- actions ----------
  def _bg(self, fn, done=None):
    def run():
      try:
        r = fn()
        if done:
          done(r)
      except Exception as e:
        self._msg = f"Navigation service error: {str(e)[:60]}"
      self._poll()
    threading.Thread(target=run, daemon=True).start()

  def _on_search(self):
    def cb(result, text):
      if result == DialogResult.CONFIRM and text.strip():
        self._msg = _ascii(f"Searching \"{text.strip()}\"...")
        self._results = []
        def done(r):
          self._results = r[:N_RESULTS]
          self._msg = "" if self._results else _ascii(f"No offline results for \"{text.strip()}\" (try the phone page when online)")
        self._bg(lambda: _http("/api/search?q=" + urllib.parse.quote(text.strip())), done)
    InputDialogSP("Search destination", "Address, place or business", callback=cb).show()

  def start_search(self, from_driving: bool = False):
    """Magnifier button: show this page with the keyboard up (only when stopped)."""
    self._search_on_show = True
    self._close_after_go = from_driving

  def _go(self, e):
    if not e:
      return
    self._results = []
    self._msg = _ascii(f"Routing to {e.get('label', '')}...")
    def done(r):
      self._msg = ""
      if self._close_after_go:
        self._close_pending = True   # handled on the UI thread in _render
    self._bg(lambda: _http("/api/go", {"lat": e["lat"], "lon": e["lon"], "label": e.get("label", "")}), done)

  def _poll(self):
    try:
      self._status = _http("/api/status", timeout=2)
      self._favs = _http("/api/favorites", timeout=2)
    except Exception:
      self._status = {}
    try:
      ips = subprocess.check_output(["hostname", "-I"], timeout=2).decode().split()
      self._ip = next((ip for ip in ips if ip.startswith(("192.168.", "10.", "172."))), ips[0] if ips else "")
    except Exception:
      pass
    self._busy = False

  # ---------- widget ----------
  def _render(self, rect):
    now = time.monotonic()
    if now - self._last_poll > 2.0 and not self._busy:
      self._last_poll, self._busy = now, True
      threading.Thread(target=self._poll, daemon=True).start()
    self._scroller.render(rect)
    if self._search_on_show:
      self._search_on_show = False
      if ui_state.is_offroad() or ui_state.sm["carState"].vEgo < 0.5:
        self._on_search()
    if self._close_pending:
      self._close_pending = self._close_after_go = False
      if self.request_close is not None:
        self.request_close()

  def show_event(self):
    self._last_poll = 0.0
    self._scroller.show_event()

  def hide_event(self):
    self._close_after_go = self._close_pending = False
