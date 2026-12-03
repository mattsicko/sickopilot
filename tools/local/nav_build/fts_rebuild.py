#!/usr/bin/env python3
"""Rebuild only the FTS table of a geocoder sqlite with the current normalization (no PBF re-parse)."""
import os, sqlite3, sys, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from geo_common import norm, state_abbr
t0 = time.time(); db = sqlite3.connect(sys.argv[1])
db.executescript("PRAGMA journal_mode=OFF; PRAGMA synchronous=OFF; DROP TABLE IF EXISTS s;")
db.execute("CREATE VIRTUAL TABLE s USING fts5(txt, tokenize='unicode61', prefix='1 2 3')")
batch = []
for r in db.execute("SELECT id,name,hn,street,city,state,zip FROM p"):
  name, hn, st, city, state, zc = r[1:]
  batch.append((r[0], norm(" ".join(x for x in (name, hn, st, city, state_abbr(state) if state else None, zc) if x))))
  if len(batch) >= 200000:
    db.executemany("INSERT INTO s(rowid,txt) VALUES (?,?)", batch); batch.clear()
db.executemany("INSERT INTO s(rowid,txt) VALUES (?,?)", batch)
db.execute("INSERT INTO s(s) VALUES('optimize')"); db.commit(); db.execute("VACUUM"); db.close()
print(f"fts rebuilt {time.time()-t0:.0f}s {os.path.getsize(sys.argv[1])/1e6:.0f} MB")
