"""LOCAL PATCH (sickopilot, 2026-12-14): bend memory - clean-drive mark, vectorised lookup == per-cell loop, drive ends."""
import os
import tempfile

import numpy as np

from openpilot.sunnypilot.selfdrive.controls.lib import bendmem_core as core
from openpilot.sunnypilot.selfdrive.controls.lib import road_ahead as RA


def _arc_track(r_m=120.0, v=15.0, acc=2.0, n=600, lat0=42.62, lon0=-73.54, hdg0=30.0):
  """a drive along a straight then a constant-radius bend, 10 Hz"""
  s = np.arange(n) * v * 0.1
  k = np.where(s > s[-1] / 2, 1.0 / r_m, 0.0)
  h = np.radians(hdg0) + np.cumsum(k * v * 0.1)
  x = np.cumsum(np.sin(h) * v * 0.1); y = np.cumsum(np.cos(h) * v * 0.1)
  return dict(lat=lat0 + y / core.M_LAT, lon=lon0 + x / (core.M_LON * np.cos(np.radians(lat0))), hdg=np.degrees(h) % 360,
              k=k, v=np.full(n, v), acc=np.full(n, acc), ok=np.ones(n, dtype=bool), t=np.arange(n) * 0.1)


def _write(tracks):
  d = tempfile.mkdtemp(); p = os.path.join(d, "bendmem.sqlite")
  cells = core.build(tracks, roads=False)
  core.write(cells, p)
  return p, cells


def test_clean_mark():
  _, cells = _write([("a", _arc_track(acc=2.0, v=15.0))])
  assert cells[5][cells[3] > 0].all()                  # one clean drive: marked
  _, cells = _write([("a", _arc_track(acc=5.0, v=15.0))])
  assert not cells[5].any()                            # GPS 5 m: not clean
  _, cells = _write([("a", _arc_track(acc=2.0, v=10.0))])
  assert not cells[5].any()                            # 22 mph: not clean


def test_lookup_matches_loop():
  rng = np.random.default_rng(0)
  tr = [(f"d{i}", _arc_track(r_m=float(rng.uniform(60, 400)), hdg0=float(rng.uniform(0, 360)), acc=float(rng.uniform(1, 6)),
                             lat0=42.62 + rng.uniform(-0.002, 0.002), lon0=-73.54 + rng.uniform(-0.002, 0.002))) for i in range(12)]
  p, _ = _write(tr)
  mem = RA.BendMemory(path=p)
  for _, d in tr[:6]:
    la, lo, br = d["lat"][::3] + 2e-5, d["lon"][::3] - 2e-5, (d["hdg"][::3] + 5) % 360
    a, na = mem.lookup(la, lo, br, with_passes=True); ca = mem.last_clean.copy()
    b, nb = mem.lookup_slow(la, lo, br, with_passes=True); cb = mem.last_clean.copy()
    assert np.array_equal(np.nan_to_num(a, nan=-1), np.nan_to_num(b, nan=-1))
    assert np.array_equal(na, nb) and np.array_equal(ca, cb)
    assert np.isfinite(a).any()


def test_drive_ends_left_out():
  class _NoRoads:
    db = object()

    def near(self, lat, lon, r_m):
      return np.zeros((0, 5))
  d = _arc_track(n=600)
  m = core.junction_turns(d["lat"], d["lon"], d["hdg"], d["v"], _NoRoads())
  s = np.arange(len(d["lat"])) * 1.5
  assert m[s < core.DRIVE_END_M - 2].all() and m[s > s[-1] - core.DRIVE_END_M + 2].all()
  assert not m[(s > 100) & (s < s[-1] / 2 - 60)].any()   # the straight middle stays


def _line_track(hdg, k_val, v=15.0, n=200, lat0=42.62, lon0=-73.54, off_m=0.0):
  s = np.arange(n) * v * 0.1
  x = np.sin(np.radians(hdg)) * s + np.cos(np.radians(hdg)) * off_m
  y = np.cos(np.radians(hdg)) * s - np.sin(np.radians(hdg)) * off_m
  return dict(lat=lat0 + y / core.M_LAT, lon=lon0 + x / (core.M_LON * np.cos(np.radians(lat0))), hdg=np.full(n, float(hdg)),
              k=np.full(n, k_val), v=np.full(n, v), acc=np.full(n, 2.0), ok=np.ones(n, dtype=bool), t=np.arange(n) * 0.1)


def test_consensus_drops_lone_merge():
  # four drives straight along a road (heading 133) + one slow merge one heading bin off (a lot exit), short, reading a
  # sharp "bend": driving along the road must not find it (the case at Averill Park Rd, 2026-12-14)
  road = _line_track(133.0, 1 / 3000)
  tr = [(f"s{i}", _line_track(133.0, 1 / 3000)) for i in range(4)] + [("merge", _line_track(115.0, 1 / 86, v=8.0, n=30, off_m=1.0))]
  p, _ = _write(tr)
  k = RA.BendMemory(path=p).lookup(road["lat"][:40], road["lon"][:40], road["hdg"][:40])
  assert np.nanmax(k) < 1 / 1000
  # a real bend all the drives agree on stays
  tr = [(f"s{i}", _line_track(133.0, 1 / 86)) for i in range(4)] + [("one", _line_track(115.0, 1 / 86, v=8.0, n=30, off_m=1.0))]
  p, _ = _write(tr)
  assert np.nanmax(RA.BendMemory(path=p).lookup(road["lat"][:40], road["lon"][:40], road["hdg"][:40])) > 1 / 100


def test_line_quality_vectorised_equals_loop():
  rng = np.random.default_rng(1)
  for trial in range(200):
    m = int(rng.integers(3, 200))
    step = float(rng.choice([0.5, 4.0, 25.0, 60.0]))
    d = np.r_[0, np.cumsum(rng.uniform(0.06, 2 * step, m - 1))]
    ang = np.cumsum(rng.normal(0, 0.05 if trial % 2 else 0.5, m))
    path = np.c_[np.r_[0, np.cumsum(np.diff(d) * np.sin(ang[:-1]))], np.r_[0, np.cumsum(np.diff(d) * np.cos(ang[:-1]))]]
    if trial % 7 == 0:
      path[:, 0] = 0.0
    s = np.arange(0, d[-1], 5.0)
    pcls = rng.integers(2, 6, m)
    a = RA.RoadAhead._line_quality(s, path, d, pcls)
    b = RA.RoadAhead._line_quality_slow(s, path, d, pcls)
    for k in b:
      assert np.allclose(a[k], b[k], atol=1e-9), (trial, k)


def test_memory_of_a_turn_off_the_road_is_ignored():
  s = np.arange(0, 450, RA.STEP_M)
  k_map = np.zeros(len(s))                              # straight road ahead
  k_mem = np.full(len(s), 1 / 3000.0)
  k_mem[(s > 200) & (s < 240)] = 1 / 40.0               # memory of a right turn you once made onto a side road here
  rej = RA.RoadAhead._mem_off_road(k_mem, k_map)
  assert rej[(s > 200) & (s < 240)].all()
  assert not rej[s < 100].any()


def test_memory_of_a_real_bend_is_kept_even_if_the_map_draws_it_badly():
  s = np.arange(0, 450, RA.STEP_M)
  k_mem = np.where((s > 200) & (s < 280), 1 / 80.0, 1 / 3000.0)   # real bend, 1 rad
  k_map = np.where((s > 230) & (s < 260), 1 / 40.0, 0.0)          # map: same turn, drawn as a tight kink 20 m later
  assert not RA.RoadAhead._mem_off_road(k_mem, k_map).any()
  k_map2 = np.where((s > 190) & (s < 330), 1 / 250.0, 0.0)        # map: drawn far too gentle and long (0.56 rad)
  assert not RA.RoadAhead._mem_off_road(k_mem, k_map2).any()
