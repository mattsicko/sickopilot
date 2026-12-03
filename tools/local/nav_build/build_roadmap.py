#!/usr/bin/env python3
"""Build compact road-map tiles for the on-screen vector map.  python3 build_roadmap.py in.osm.pbf out.sqlite nodecache
tile = 0.02 deg cell, key = (lat_idx << 16) | lon_idx with lat_idx=int((lat+90)/0.02), lon_idx=int((lon+180)/0.02)
blob = zlib( repeated: uint8 class, uint16 npts, npts x (int32 lat_e6, int32 lon_e6) )
"""
import os, sqlite3, struct, sys, time, zlib
import osmium

PBF, OUT, CACHE = sys.argv[1:4]
T = 0.02
CLS = {"motorway": 0, "trunk": 1, "primary": 2, "secondary": 3, "tertiary": 4, "unclassified": 5, "residential": 5,
       "living_street": 5, "road": 5, "motorway_link": 6, "trunk_link": 6, "primary_link": 6, "secondary_link": 6, "tertiary_link": 6}
t0 = time.time()
tiles = {}   # key -> bytearray
n = 0
idx = osmium.index.create_map(f"sparse_file_array,{CACHE}")
fp = osmium.FileProcessor(PBF, osmium.osm.NODE | osmium.osm.WAY).with_locations(idx).with_filter(osmium.filter.KeyFilter("highway"))
for o in fp:
  if not o.is_way():
    continue
  c = CLS.get(o.tags.get("highway"))
  if c is None:
    continue
  pts = [(int(nd.location.lat * 1e6), int(nd.location.lon * 1e6)) for nd in o.nodes if nd.location.valid()]
  if len(pts) < 2:
    continue
  rec = struct.pack("<BH", c, len(pts)) + b"".join(struct.pack("<ii", la, lo) for la, lo in pts)
  keys = {(int((la / 1e6 + 90) / T) << 16) | int((lo / 1e6 + 180) / T) for la, lo in pts}
  for k in keys:
    tiles.setdefault(k, bytearray()).extend(rec)
  n += 1
  if n % 500000 == 0:
    print(f"{time.time()-t0:6.0f}s ways={n:,} tiles={len(tiles):,}", flush=True)
if os.path.exists(OUT):
  os.remove(OUT)
db = sqlite3.connect(OUT)
db.execute("CREATE TABLE t(k INTEGER PRIMARY KEY, d BLOB)")
db.executemany("INSERT INTO t VALUES (?,?)", ((k, zlib.compress(bytes(v), 6)) for k, v in tiles.items()))
db.commit(); db.execute("VACUUM"); db.close()
print(f"done {time.time()-t0:.0f}s ways={n:,} tiles={len(tiles):,} {os.path.getsize(OUT)/1e6:.0f} MB", flush=True)
