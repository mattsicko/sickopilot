"""Offline address/place search over the geocoder SQLite (runs on the comma; pure stdlib)."""
import math, os, sqlite3, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from geo_common import norm_tokens

KIND_W = {"addr": 0.0, "poi": 0.5, "place": 0.0, "street": 1.0}


def km(a, b, c, d):
  k = math.cos(math.radians((a + c) / 2))
  return 111.2 * math.hypot(a - c, (b - d) * k)


def label(r):
  kind, name, hn, st, city, state, z = r[1:8]
  addr = " ".join(x for x in (hn, st) if x)
  place = ", ".join(x for x in (city, state.upper() if state and len(state) == 2 else state) if x)
  if kind == "addr":
    a = ", ".join(x for x in (addr, place) if x)
    return f"{name} — {a}" if name else a
  if kind == "street":
    return ", ".join(x for x in (st, place) if x)
  if kind == "place":
    return ", ".join(x for x in (name, state) if x)
  return " — ".join(x for x in (name, ", ".join(y for y in (addr, place) if y)) if x)


class Geocoder:
  def __init__(self, path):
    self.db = sqlite3.connect(f"file:{path}?mode=ro", uri=True, check_same_thread=False)

  def _fts(self, toks, limit, prefix_last=True):
    # numbers + all but the last word must match exactly; the last word is prefix-matched (typing as you go)
    q = " AND ".join(f'"{t}"' + ("*" if prefix_last and i == len(toks) - 1 and not t.isdigit() else "") for i, t in enumerate(toks))
    return self.db.execute(
      "SELECT p.id,p.kind,p.name,p.hn,p.street,p.city,p.state,p.zip,p.lat,p.lon,p.rank,bm25(s) FROM s JOIN p ON p.id=s.rowid "
      "WHERE s MATCH ? ORDER BY bm25(s) LIMIT ?", (q, limit)).fetchall()

  def search(self, query, near=None, n=8):
    toks = norm_tokens(query, query=True)
    if not toks:
      return []
    nums = {t for t in toks if t.isdigit()}
    rows = self._fts(toks, 400)
    relaxed = False
    if nums and not any(r[3] and r[3].lower() in nums for r in rows):
      # that house number isn't mapped in OSM -> offer the street itself (closest point to town), flagged
      words = [t for t in toks if t not in nums]
      rows = [r for r in self._fts(words, 400) if r[1] in ("street", "addr")] if words else []
      relaxed = True
    out = []
    for r in rows:
      s = r[11] + KIND_W.get(r[1], 1.0) + 0.1 * r[10]
      if nums and r[3] and r[3].lower() in nums:
        s -= 5
      if relaxed and r[1] == "street":
        s -= 3
      if near:
        s += 2.0 * math.log1p(km(near[0], near[1], r[8], r[9]) / 5)
      out.append((s, r))
    out.sort(key=lambda x: x[0])
    res, seen = [], set()
    for s, r in out:
      lab = label(r) if not (relaxed and r[1] == "addr") else ", ".join(x for x in (r[4], r[5]) if x)
      if lab in seen:
        continue
      seen.add(lab)
      res.append(dict(label=lab + (" (street only)" if relaxed else ""), kind=r[1], lat=r[8], lon=r[9],
                      dist_km=round(km(near[0], near[1], r[8], r[9]), 1) if near else None))
      if len(res) >= n:
        break
    return res


if __name__ == "__main__":
  g = Geocoder(sys.argv[1])
  near = tuple(map(float, sys.argv[3].split(","))) if len(sys.argv) > 3 else None
  for x in g.search(sys.argv[2], near):
    print(f"  {x['kind']:6s} {x['label']}  ({x['lat']:.5f},{x['lon']:.5f}) {x['dist_km'] if x['dist_km'] is not None else ''}")
