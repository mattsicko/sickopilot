"""Shared address normalization for the offline geocoder (index build on dellprox + search on the comma)."""
import re, unicodedata

ABBR = {
  "street": "st", "road": "rd", "avenue": "ave", "av": "ave", "drive": "dr", "lane": "ln", "court": "ct", "boulevard": "blvd",
  "place": "pl", "terrace": "ter", "highway": "hwy", "route": "rte", "parkway": "pkwy", "circle": "cir", "trail": "trl",
  "turnpike": "tpke", "expressway": "expy", "square": "sq", "mount": "mt", "mountain": "mtn", "saint": "st", "fort": "ft",
  "point": "pt", "heights": "hts", "center": "ctr", "centre": "ctr", "crossing": "xing", "extension": "ext", "hollow": "holw",
  "north": "n", "south": "s", "east": "e", "west": "w", "northeast": "ne", "northwest": "nw", "southeast": "se", "southwest": "sw",
  "state": "state", "county": "co", "and": "", "&": "", "the": "",
}
STATES = {
  "new york": "ny", "new jersey": "nj", "pennsylvania": "pa", "connecticut": "ct", "massachusetts": "ma", "rhode island": "ri",
  "vermont": "vt", "new hampshire": "nh", "maine": "me",
}
_tok = re.compile(r"[a-z0-9]+")


def fold(s: str) -> str:
  return unicodedata.normalize("NFKD", s or "").encode("ascii", "ignore").decode().lower()


def state_abbr(s: str) -> str:
  """only for the addr:state field (index side)"""
  f = fold(s).strip()
  return STATES.get(f, f)


def fold_query(q: str) -> str:
  """a full state name only at the END of a query becomes its abbreviation ('..., albany new york' -> '... ny')
  so streets like 'Pennsylvania Ave' / 'Maine St' keep their names"""
  f = fold(q).rstrip(" ,")
  for full, ab in STATES.items():
    if f.endswith(" " + full) or f.endswith("," + full):
      return f[: -len(full)] + ab
  return f


def norm_tokens(s: str, query: bool = False) -> list[str]:
  out = []
  for t in _tok.findall(fold_query(s) if query else fold(s)):
    t = ABBR.get(t, t)
    if t:
      out.append(t)
  return out


def norm(s: str) -> str:
  return " ".join(norm_tokens(s))
