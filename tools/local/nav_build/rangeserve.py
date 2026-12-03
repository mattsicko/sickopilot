#!/usr/bin/env python3
"""Tiny read-only static file server with HTTP Range support (resumable downloads). rangeserve.py DIR PORT"""
import os, sys
from http.server import ThreadingHTTPServer, SimpleHTTPRequestHandler

ROOT, PORT = os.path.abspath(sys.argv[1]), int(sys.argv[2])


class H(SimpleHTTPRequestHandler):
  def __init__(self, *a, **k):
    super().__init__(*a, directory=ROOT, **k)

  def log_message(self, fmt, *a):
    sys.stderr.write("%s %s\n" % (self.address_string(), fmt % a))

  def send_head(self):
    path = self.translate_path(self.path)
    if not os.path.isfile(path):
      return super().send_head()
    size = os.path.getsize(path)
    rng = self.headers.get("Range")
    f = open(path, "rb")
    if rng and rng.startswith("bytes="):
      a, _, b = rng[6:].partition("-")
      start = int(a) if a else 0
      end = int(b) if b else size - 1
      if start >= size:
        f.close(); self.send_error(416); return None
      f.seek(start)
      self.send_response(206)
      self.send_header("Content-Range", f"bytes {start}-{end}/{size}")
      self.send_header("Content-Length", str(end - start + 1))
    else:
      self.send_response(200)
      self.send_header("Content-Length", str(size))
    self.send_header("Content-Type", "application/octet-stream")
    self.send_header("Accept-Ranges", "bytes")
    self.end_headers()
    return f


ThreadingHTTPServer(("0.0.0.0", PORT), H).serve_forever()
