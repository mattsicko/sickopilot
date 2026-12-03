"""
LOCAL PATCH (2026-12-03): on-screen navigation (turn banner + heading-up vector map) for the raylib UI.

Data: navInstruction / navRoute from navd, gpsLocationExternal, road tiles from /data/nav/roads.sqlite.
The map is drawn into an off-screen texture at most MAP_HZ times per second (cheap to blit every frame).
Everything is wrapped so a failure here can never take down the driving UI (it just stops drawing the map).
"""
import math, os, sqlite3, struct, time, zlib
from collections import OrderedDict
import numpy as np
import pyray as rl

from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached

ROADS_DB = os.getenv("NAV_ROADS_DB", "/data/nav/roads.sqlite")         # env overrides = desktop preview
FLAG_MAP = os.getenv("NAV_MAP_FLAG", "/data/panda_fw/nav_map_enabled")
TILE = 0.02
MAP_HZ = 4.0
BG = rl.Color(18, 22, 28, 255)
ROUTE = rl.Color(0, 200, 200, 255)
ROUTE_CASING = rl.Color(0, 90, 90, 255)
# class: (width px, color)   0 motorway 1 trunk 2 primary 3 secondary 4 tertiary 5 local 6 link
STYLE = {5: (3.0, rl.Color(70, 78, 90, 255)), 4: (5.0, rl.Color(95, 104, 118, 255)), 3: (6.0, rl.Color(120, 128, 140, 255)),
         2: (7.0, rl.Color(150, 140, 110, 255)), 6: (5.0, rl.Color(150, 130, 90, 255)), 1: (8.0, rl.Color(185, 150, 90, 255)),
         0: (9.0, rl.Color(215, 160, 80, 255))}
DRAW_ORDER = [5, 4, 3, 6, 2, 1, 0]
M_PER_DEG_LAT = 110540.0
M_PER_DEG_LON = 111320.0
try:
  from zoneinfo import ZoneInfo
  LOCAL_TZ = ZoneInfo("America/New_York")
except Exception:
  LOCAL_TZ = None


def _tri(a, b, c, col):
  # raylib needs counter-clockwise order; draw both windings so orientation never matters
  rl.draw_triangle(a, b, c, col)
  rl.draw_triangle(a, c, b, col)


def _ascii(t):
  # the UI font only has basic Latin; swap common typographic characters
  for a, b in (("\u2014", "-"), ("\u2013", "-"), ("\u2019", "'"), ("\u2018", "'"), ("\u201c", '"'), ("\u201d", '"'), ("\u2026", "..."), ("\u00b7", "|")):
    t = t.replace(a, b)
  return t.encode("ascii", "replace").decode()


def _fmt_dist(m, metric):
  if metric:
    return f"{int(round(m / 10.0) * 10)} m" if m < 1000 else f"{m / 1000:.1f} km"
  ft = m * 3.281
  return f"{int(round(ft / 50.0) * 50)} ft" if ft < 1000 else f"{m / 1609.34:.1f} mi"


class RoadTiles:
  def __init__(self, path=ROADS_DB, cap=64):
    self.db = sqlite3.connect(f"file:{path}?mode=ro", uri=True, check_same_thread=False) if os.path.exists(path) else None
    self.cache: OrderedDict = OrderedDict()
    self.cap = cap

  def tile(self, k):
    if k in self.cache:
      self.cache.move_to_end(k)
      return self.cache[k]
    by_cls = {}
    if self.db is not None:
      row = self.db.execute("SELECT d FROM t WHERE k=?", (k,)).fetchone()
      if row:
        b = zlib.decompress(row[0]); i = 0
        while i < len(b):
          c, n = struct.unpack_from("<BH", b, i); i += 3
          pts = np.frombuffer(b, dtype="<i4", count=2 * n, offset=i).reshape(n, 2).astype(np.float64) / 1e6
          i += 8 * n
          by_cls.setdefault(c, []).append(pts)
    self.cache[k] = by_cls
    if len(self.cache) > self.cap:
      self.cache.popitem(last=False)
    return by_cls

  def around(self, lat, lon, radius_m):
    dlat = radius_m / M_PER_DEG_LAT
    dlon = radius_m / (M_PER_DEG_LON * max(0.2, math.cos(math.radians(lat))))
    i0, i1 = int((lat - dlat + 90) / TILE), int((lat + dlat + 90) / TILE)
    j0, j1 = int((lon - dlon + 180) / TILE), int((lon + dlon + 180) / TILE)
    out = {}
    for i in range(i0, i1 + 1):
      for j in range(j0, j1 + 1):
        for c, lst in self.tile((i << 16) | j).items():
          out.setdefault(c, []).extend(lst)
    return out


class NavView:
  def __init__(self):
    self.tiles = None
    self._rt = None
    self._rt_size = (0, 0)
    self._last_map_t = 0.0
    self._route_pts = None
    self._route_ver = None
    self._pos = None
    self._heading = 0.0
    self._broken = False
    self._font = gui_app.font(FontWeight.BOLD)
    self._font_med = gui_app.font(FontWeight.MEDIUM)

  # ---------- state ----------
  def active(self) -> bool:
    if self._broken or not os.path.exists(FLAG_MAP):
      return False
    try:
      sm = ui_state.sm
      return sm.valid.get("navInstruction", False) and sm["navInstruction"].distanceRemaining > 0 and \
        (time.monotonic() - sm.recv_time["navInstruction"]) < 5
    except Exception:
      return False

  def _update_state(self):
    sm = ui_state.sm
    if sm.updated["navRoute"] or self._route_pts is None:
      coords = sm["navRoute"].coordinates
      if len(coords):
        self._route_pts = np.array([[c.latitude, c.longitude] for c in coords], dtype=np.float64)
    g = sm["gpsLocationExternal"]
    if g.hasFix:
      self._pos = (g.latitude, g.longitude)
      if g.speed > 1.5:
        # smooth heading (shortest-angle low-pass)
        d = ((g.bearingDeg - self._heading + 540) % 360) - 180
        self._heading = (self._heading + 0.35 * d) % 360

  # ---------- drawing ----------
  def render(self, rect: rl.Rectangle):
    try:
      self._render(rect)
    except Exception:
      import traceback; traceback.print_exc()
      self._broken = True   # never crash the UI because of the map

  def _render(self, rect):
    self._update_state()
    if self.tiles is None:
      self.tiles = RoadTiles()
    rl.draw_rectangle_rec(rect, BG)
    w, h = int(rect.width), int(rect.height)
    use_rt = getattr(gui_app, "_render_texture", None) is None
    now = time.monotonic()
    if use_rt:
      if self._rt is None or self._rt_size != (w, h):
        if self._rt is not None:
          rl.unload_render_texture(self._rt)
        self._rt, self._rt_size = rl.load_render_texture(w, h), (w, h)
        self._last_map_t = 0.0
      if now - self._last_map_t > 1.0 / MAP_HZ:
        self._last_map_t = now
        rl.begin_texture_mode(self._rt)
        rl.clear_background(BG)
        self._draw_map(rl.Rectangle(0, 0, w, h))
        rl.end_texture_mode()
      rl.draw_texture_rec(self._rt.texture, rl.Rectangle(0, 0, w, -h), rl.Vector2(rect.x, rect.y), rl.WHITE)
    else:
      rl.begin_scissor_mode(int(rect.x), int(rect.y), w, h)
      self._draw_map(rect)
      rl.end_scissor_mode()
    self._draw_car(rect)
    self._draw_banner(rect)
    self._draw_footer(rect)

  def _xf(self, latlon, lat0, lon0, s, cx, cy):
    """lat/lon (N,2) -> screen (N,2) float32, heading-up"""
    x = (latlon[:, 1] - lon0) * M_PER_DEG_LON * math.cos(math.radians(lat0))
    y = (latlon[:, 0] - lat0) * M_PER_DEG_LAT
    a = math.radians(self._heading)
    xr = x * math.cos(a) - y * math.sin(a)
    yr = x * math.sin(a) + y * math.cos(a)
    return np.ascontiguousarray(np.stack([cx + xr * s, cy - yr * s], axis=1), dtype=np.float32)

  def _line(self, pts, width, color):
    if len(pts) >= 2:
      rl.draw_spline_linear(rl.ffi.cast("Vector2 *", pts.ctypes.data), len(pts), width, color)

  def _draw_map(self, r):
    if self._pos is None:
      return
    lat0, lon0 = self._pos
    v = max(0.0, ui_state.sm["carState"].vEgo)
    view_m = float(np.interp(v, [0, 15, 30], [350, 700, 1300]))   # metres shown top-to-bottom
    s = r.height / view_m
    cx, cy = r.x + r.width / 2, r.y + r.height * 0.70
    radius = view_m * 1.0
    roads = self.tiles.around(lat0, lon0, radius) if self.tiles else {}
    for c in DRAW_ORDER:
      if c not in roads:
        continue
      wpx, col = STYLE[c]
      for pts in roads[c]:
        self._line(self._xf(pts, lat0, lon0, s, cx, cy), wpx, col)
    if self._route_pts is not None and len(self._route_pts) > 1:
      rp = self._xf(self._route_pts, lat0, lon0, s, cx, cy)
      # only the part near the screen (cheap cull)
      m = (rp[:, 0] > r.x - 2000) & (rp[:, 0] < r.x + r.width + 2000) & (rp[:, 1] > r.y - 2000) & (rp[:, 1] < r.y + r.height + 2000)
      if m.any():
        idx = np.where(m)[0]
        rp = np.ascontiguousarray(rp[max(0, idx[0] - 1): idx[-1] + 2])
        self._line(rp, 16.0, ROUTE_CASING)
        self._line(rp, 10.0, ROUTE)

  def _draw_car(self, r):
    cx, cy = r.x + r.width / 2, r.y + r.height * 0.70
    rl.draw_circle(int(cx), int(cy), 26, rl.Color(255, 255, 255, 60))
    _tri(rl.Vector2(cx, cy - 24), rl.Vector2(cx - 17, cy + 18), rl.Vector2(cx + 17, cy + 18), rl.WHITE)
    _tri(rl.Vector2(cx, cy - 14), rl.Vector2(cx - 9, cy + 10), rl.Vector2(cx + 9, cy + 10), ROUTE)

  @staticmethod
  def _arrow(x, y, sz, typ, mod, col):
    """simple maneuver glyph centered at x,y"""
    t = (lambda px, py: rl.Vector2(x + px * sz, y + py * sz))
    lw = max(6.0, sz * 0.18)
    if typ == "arrive":
      rl.draw_circle(int(x), int(y), sz * 0.45, col); rl.draw_circle(int(x), int(y), sz * 0.2, BG); return
    if "uturn" in mod:
      rl.draw_line_ex(t(0.3, 0.8), t(0.3, -0.2), lw, col); rl.draw_ring(t(0, -0.2), sz * 0.3 - lw / 2, sz * 0.3 + lw / 2, 180, 360, 24, col)
      rl.draw_line_ex(t(-0.3, -0.2), t(-0.3, 0.3), lw, col); _tri(t(-0.55, 0.25), t(-0.05, 0.25), t(-0.3, 0.6), col); return
    ang = {"left": -90, "right": 90, "slight left": -45, "slight right": 45, "sharp left": -135, "sharp right": 135}.get(mod, 0)
    rl.draw_line_ex(t(0, 0.8), t(0, 0.05), lw, col)
    a = math.radians(ang)
    ex, ey = 0.55 * math.sin(a), 0.05 - 0.55 * math.cos(a)
    rl.draw_line_ex(t(0, 0.05), t(ex, ey), lw, col)
    hx, hy = math.sin(a), -math.cos(a)        # head direction
    px, py = -hy, hx                          # perpendicular
    tip = t(ex + 0.28 * hx, ey + 0.28 * hy)
    _tri(tip, t(ex - 0.22 * px, ey - 0.22 * py), t(ex + 0.22 * px, ey + 0.22 * py), col)

  def _draw_banner(self, r):
    ni = ui_state.sm["navInstruction"]
    metric = getattr(ui_state, "is_metric", False)
    bh = 190
    box = rl.Rectangle(r.x + 16, r.y + 16, r.width - 32, bh)
    rl.draw_rectangle_rounded(box, 0.18, 12, rl.Color(10, 60, 60, 235))
    self._arrow(box.x + 95, box.y + bh / 2, 110, ni.maneuverType, ni.maneuverModifier, rl.WHITE)
    tx = box.x + 190
    rl.draw_text_ex(self._font, _fmt_dist(ni.maneuverDistance, metric), rl.Vector2(tx, box.y + 22), 74, 0, rl.WHITE)
    street = _ascii(ni.maneuverPrimaryText or "")
    maxw = box.width - (tx - box.x) - 20
    while street and measure_text_cached(self._font_med, street, 50).x > maxw:
      street = street[:-2]
    rl.draw_text_ex(self._font_med, street, rl.Vector2(tx, box.y + 112), 50, 0, rl.Color(220, 240, 240, 255))

  def _draw_footer(self, r):
    ni = ui_state.sm["navInstruction"]
    metric = getattr(ui_state, "is_metric", False)
    fh = 110
    box = rl.Rectangle(r.x + 16, r.y + r.height - fh - 16, r.width - 32, fh)
    rl.draw_rectangle_rounded(box, 0.25, 12, rl.Color(0, 0, 0, 200))
    g = ui_state.sm["gpsLocationExternal"]
    now = g.unixTimestampMillis / 1000.0 if g.hasFix and g.unixTimestampMillis > 1.7e12 else time.time()   # device clock can be wrong
    import datetime
    eta = datetime.datetime.fromtimestamp(now + ni.timeRemaining, LOCAL_TZ) if LOCAL_TZ else datetime.datetime.fromtimestamp(now + ni.timeRemaining)
    mins = int(round(ni.timeRemaining / 60))
    left = f"{mins} min" if mins < 60 else f"{mins // 60} h {mins % 60} min"
    txt = f"{eta.strftime('%-I:%M %p')}   |   {left}   |   {_fmt_dist(ni.distanceRemaining, metric)}"
    sz = measure_text_cached(self._font_med, txt, 48)
    rl.draw_text_ex(self._font_med, txt, rl.Vector2(box.x + (box.width - sz.x) / 2, box.y + (fh - sz.y) / 2), 48, 0, rl.WHITE)
