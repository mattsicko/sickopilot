#!/usr/bin/env python3
"""Build the offline geocoder SQLite (FTS5) from an OSM extract.  python3 build_geocoder.py in.osm.pbf out.sqlite nodecache"""
import math, os, sqlite3, sys, time
import osmium
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from geo_common import norm, state_abbr

PBF, OUT, CACHE = sys.argv[1], sys.argv[2], sys.argv[3]
POI_KEYS = ("amenity", "shop", "tourism", "leisure", "office", "craft", "healthcare", "aeroway", "railway", "public_transport", "historic")
PLACE_RANK = {"city": 1, "town": 2, "suburb": 3, "village": 3, "neighbourhood": 4, "hamlet": 4, "quarter": 4, "locality": 5, "isolated_dwelling": 6}
ROAD = {"motorway", "trunk", "primary", "secondary", "tertiary", "unclassified", "residential", "living_street", "service",
        "motorway_link", "trunk_link", "primary_link", "secondary_link", "tertiary_link", "road"}

t0 = time.time()
if os.path.exists(OUT):
  os.remove(OUT)
db = sqlite3.connect(OUT)
db.executescript("""
PRAGMA journal_mode=OFF; PRAGMA synchronous=OFF;
CREATE TABLE p(id INTEGER PRIMARY KEY, kind TEXT, name TEXT, hn TEXT, street TEXT, city TEXT, state TEXT, zip TEXT,
               cat TEXT, lat REAL, lon REAL, rank INTEGER);
""")
rows, places, streets = [], [], {}


def centroid(w):
  la = lo = n = 0
  for nd in w.nodes:
    if nd.location.valid():
      la += nd.location.lat; lo += nd.location.lon; n += 1
  return (la / n, lo / n) if n else None


def flush():
  db.executemany("INSERT INTO p(kind,name,hn,street,city,state,zip,cat,lat,lon,rank) VALUES (?,?,?,?,?,?,?,?,?,?,?)", rows)
  rows.clear()


idx = osmium.index.create_map(f"sparse_file_array,{CACHE}")
fp = (osmium.FileProcessor(PBF, osmium.osm.NODE | osmium.osm.WAY)
      .with_locations(idx)
      .with_filter(osmium.filter.KeyFilter("addr:housenumber", "name", "place")))
n = 0
for o in fp:
  n += 1
  t = o.tags
  if o.is_node():
    if not o.location.valid():
      continue
    ll = (o.location.lat, o.location.lon)
  else:
    ll = centroid(o)
    if not ll:
      continue
  name, hn = t.get("name"), t.get("addr:housenumber")
  st, city, state, zc = t.get("addr:street"), t.get("addr:city"), t.get("addr:state"), t.get("addr:postcode")
  if o.is_node() and "place" in t and name and t["place"] in PLACE_RANK:
    places.append((ll[0], ll[1], name, PLACE_RANK[t["place"]]))
    rows.append(("place", name, None, None, None, state, zc, t["place"], ll[0], ll[1], PLACE_RANK[t["place"]]))
  if hn and st:
    rows.append(("addr", name, hn, st, city, state, zc, None, ll[0], ll[1], 10))
  if name and not hn:
    cat = next((f"{k}={t[k]}" for k in POI_KEYS if k in t), None)
    if cat:
      rows.append(("poi", name, None, st, city, state, zc, cat, ll[0], ll[1], 6))
  if o.is_way() and name and t.get("highway") in ROAD:
    key = (name, round(ll[0], 1), round(ll[1], 1))   # one entry per street per ~10 km cell
    if key not in streets:
      streets[key] = ll
  if len(rows) >= 200000:
    flush()
  if n % 2000000 == 0:
    print(f"{time.time()-t0:7.0f}s objects={n:,} streets={len(streets):,}", flush=True)
flush()
for (name, _, _), ll in streets.items():
  rows.append(("street", None, None, name, None, None, None, None, ll[0], ll[1], 8))
flush()
db.commit()
print(f"{time.time()-t0:.0f}s parsed; places={len(places):,} streets={len(streets):,}", flush=True)

# fill missing city with nearest town/village (grid lookup, 0.2 deg cells, <= ~15 km)
grid = {}
for la, lo, nm, rk in places:
  if rk <= 3:
    grid.setdefault((int(la * 5), int(lo * 5)), []).append((la, lo, nm))


def nearest(la, lo):
  best, bd = None, 0.15 ** 2
  ci, cj = int(la * 5), int(lo * 5)
  k = math.cos(math.radians(la)) ** 2
  for i in (ci - 1, ci, ci + 1):
    for j in (cj - 1, cj, cj + 1):
      for pla, plo, nm in grid.get((i, j), ()):
        d = (pla - la) ** 2 + k * (plo - lo) ** 2
        if d < bd:
          best, bd = nm, d
  return best


cur = db.execute("SELECT id,lat,lon FROM p WHERE city IS NULL AND kind IN ('addr','poi','street')")
upd = []
for i, la, lo in cur:
  c = nearest(la, lo)
  if c:
    upd.append((c, i))
db.executemany("UPDATE p SET city=? WHERE id=?", upd)
db.commit()
print(f"{time.time()-t0:.0f}s filled city for {len(upd):,}", flush=True)

# full-text index over normalized text
db.execute("CREATE VIRTUAL TABLE s USING fts5(txt, tokenize='unicode61', prefix='1 2 3')")
batch = []
for r in db.execute("SELECT id,name,hn,street,city,state,zip FROM p"):
  name, hn, st, city, state, zc = r[1:]
  batch.append((r[0], norm(" ".join(x for x in (name, hn, st, city, state_abbr(state) if state else None, zc) if x))))
  if len(batch) >= 200000:
    db.executemany("INSERT INTO s(rowid,txt) VALUES (?,?)", batch); batch.clear()
db.executemany("INSERT INTO s(rowid,txt) VALUES (?,?)", batch)
db.execute("INSERT INTO s(s) VALUES('optimize')")
db.commit()
for k, c in db.execute("SELECT kind,count(*) FROM p GROUP BY kind"):
  print(f"  {k:7s} {c:,}")
db.execute("VACUUM")
db.close()
print(f"done {time.time()-t0:.0f}s  {os.path.getsize(OUT)/1e6:.0f} MB")
