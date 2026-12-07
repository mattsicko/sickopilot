"""
LOCAL PATCH (sickopilot, 2026-12-04): "flag this moment" button, bottom right of the driving screen (mirrors the
driver-monitoring icon on the left). Tap it when something on the drive should be reviewed later.

A tap:
  - sends bookmarkButton -> feedbackd -> userBookmark in the drive log; loggerd then marks the segment so the
    deleter keeps it (and the two before it) when storage fills up - for the 5 most recent flags (deleter.PRESERVE_COUNT)
  - appends {"t": epoch, "route": ..., "mono": logMonoTime-clock seconds} to BOOKMARK_FILE, which sdr's commasync
    copies home so flagged moments can be found without opening every log
  - turns the button green with "Flagged" for a moment (and counts the flags of this drive)
"""
import json
import os
import time

import pyray as rl

import cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

BOOKMARK_FILE = os.getenv("SP_BOOKMARK_FILE", "/data/sp_bookmarks.jsonl")
BTN_SIZE = 192
FLASH_S = 2.5
DEBOUNCE_S = 1.5
BG = rl.Color(0, 0, 0, 120)
BG_DONE = rl.Color(23, 134, 68, 235)
WHITE = rl.Color(255, 255, 255, 255)


class FlagButton(Widget):
  def __init__(self):
    super().__init__()
    self._pm = messaging.PubMaster(['bookmarkButton'])
    self._params = Params()
    self._font = gui_app.font(FontWeight.BOLD)
    self._rect = rl.Rectangle(0, 0, BTN_SIZE, BTN_SIZE)
    self._last_tap = 0.0
    self._flash_until = 0.0
    self._route = None
    self._route_check = 0.0
    self.count = 0

  def _current_route(self):
    try:
      r = self._params.get("CurrentRoute")
      return (r.decode() if isinstance(r, bytes) else str(r)) if r else None
    except Exception:
      return None

  def _check_new_drive(self, now: float) -> None:
    """once a second: a new drive name means the badge starts over (it used to wait for the first tap of the drive)"""
    if now - self._route_check < 1.0:
      return
    self._route_check = now
    route = self._current_route()
    if route and route != self._route:
      self._route, self.count = route, 0

  def place(self, content: rl.Rectangle, border: float) -> None:
    """bottom right corner, same inset as the driver-monitoring icon on the left"""
    self._rect.x = content.x + content.width - border - BTN_SIZE
    self._rect.y = content.y + content.height - border - BTN_SIZE

  def _handle_mouse_release(self, _):
    super()._handle_mouse_release(_)
    now = time.monotonic()
    if now - self._last_tap < DEBOUNCE_S:
      return
    self._last_tap = now
    self._flash_until = now + FLASH_S
    # current drive: read every tap - the screen app stays up across drives, so a cached name would be the first drive's
    route = self._current_route()
    if route != self._route:   # new drive: the count starts over
      self._route, self.count = route, 0
    self.count += 1
    try:
      msg = messaging.new_message('bookmarkButton')
      msg.valid = True
      self._pm.send('bookmarkButton', msg)
    except Exception:
      cloudlog.exception("flag button: bookmark send failed")
    try:
      with open(BOOKMARK_FILE, "a") as f:
        f.write(json.dumps({"t": round(time.time(), 2), "mono": round(time.monotonic(), 2), "route": self._route}) + "\n")
    except Exception:
      cloudlog.exception("flag button: bookmark file write failed")
    cloudlog.info(f"flag button: moment flagged ({self.count} this drive)")

  @staticmethod
  def _draw_flag(cx, cy, col):
    """white flag on a pole, ~96 px tall, centred on (cx, cy)"""
    px, top, bottom = cx - 30, cy - 46, cy + 48
    rl.draw_rectangle_rounded(rl.Rectangle(px - 5, top - 2, 10, bottom - top + 2), 1.0, 6, col)       # pole
    # cloth: slight wave, swallow-tail free edge
    w, h = 66, 46
    pts = [(px + 4, top), (px + 4 + w * 0.5, top + 6), (px + 4 + w, top - 2), (px + 4 + w - 14, top + h * 0.5),
           (px + 4 + w, top + h + 2), (px + 4 + w * 0.5, top + h + 6), (px + 4, top + h)]
    c = rl.Vector2(px + 4 + w * 0.42, top + h * 0.5)
    for (x1, y1), (x2, y2) in zip(pts, pts[1:] + pts[:1]):
      rl.draw_triangle(c, rl.Vector2(x2, y2), rl.Vector2(x1, y1), col)
      rl.draw_triangle(c, rl.Vector2(x1, y1), rl.Vector2(x2, y2), col)   # either winding order

  def _render(self, rect: rl.Rectangle) -> None:
    self._check_new_drive(time.monotonic())
    cx = int(self._rect.x + BTN_SIZE / 2)
    cy = int(self._rect.y + BTN_SIZE / 2)
    flashing = time.monotonic() < self._flash_until
    rl.draw_circle(cx, cy, BTN_SIZE / 2, BG_DONE if flashing else BG)
    self._draw_flag(cx, cy, rl.Color(255, 255, 255, 160 if self.is_pressed else 255))
    if self.count:   # flags this drive, small badge top right of the circle
      r = 30
      bx, by = int(cx + BTN_SIZE * 0.35), int(cy - BTN_SIZE * 0.35)
      rl.draw_circle(bx, by, r, BG_DONE)
      t = str(self.count)
      sz = measure_text_cached(self._font, t, 38)
      rl.draw_text_ex(self._font, t, rl.Vector2(bx - sz.x / 2, by - sz.y / 2), 38, 0, WHITE)
    if flashing:      # confirmation above the button
      t = "Flagged"
      sz = measure_text_cached(self._font, t, 48)
      x, y = cx - sz.x / 2, self._rect.y - 24 - sz.y
      rl.draw_rectangle_rounded(rl.Rectangle(x - 22, y - 8, sz.x + 44, sz.y + 16), 0.5, 10, BG_DONE)
      rl.draw_text_ex(self._font, t, rl.Vector2(x, y), 48, 0, WHITE)
