#!/bin/bash
# Runs ON THE COMMA (nohup, background). Pulls the offline-nav data bundle from dellprox, resumable + rate-limited,
# pauses while the car is onroad, verifies sha256, decompresses, then writes valhalla.json last (that activates navd).
# Usage: nohup bash /data/nav/nav_fetch.sh http://192.168.68.81:8099 >> /data/nav/install.log 2>&1 &
set -u
SRC=${1:-http://192.168.68.81:8099}
NAV=/data/nav; DL=$NAV/dl; RATE=${RATE:-2M}
mkdir -p $DL
log() { echo "$(date '+%F %T') $*"; }
onroad() { [ "$(cat /data/params/d/IsOnroad 2>/dev/null)" = "1" ]; }
wait_offroad() { while onroad; do log "car onroad - paused"; sleep 60; done; }

curl -sf --retry 20 --retry-delay 10 --retry-all-errors -o $DL/manifest.txt "$SRC/manifest.txt" || { log "cannot fetch manifest"; exit 1; }
# need = all unpacked files (not yet installed) + the biggest compressed download + 500 MB margin
need=$(while read -r n sz sh o u; do [ -f "$NAV/$o.ok" ] || echo "$sz ${u:-$sz}"; done < $DL/manifest.txt | awk '{u+=$2; if ($1>m) m=$1} END {printf "%d", (u+m)/1048576+500}')
free=$(df -m --output=avail /data | tail -1)
log "manifest ok; need ~${need} MB (download + unpack), free ${free} MB"
[ "$free" -gt "$need" ] || { log "NOT ENOUGH SPACE"; exit 1; }

while read -r name size sha out unpacked; do
  [ -f "$NAV/$out.ok" ] && { log "$out already installed"; continue; }
  f=$DL/$name
  while true; do
    wait_offroad
    have=$(stat -c %s "$f" 2>/dev/null || echo 0)
    [ "$have" -ge "$size" ] && break
    log "downloading $name ($((have/1048576))/$((size/1048576)) MB)"
    # background curl so we can stop it if the car turns on
    nice -n 19 ionice -c3 curl -s -C - --limit-rate $RATE --speed-time 60 --speed-limit 1000 -o "$f" "$SRC/$name" &
    cp=$!
    while kill -0 $cp 2>/dev/null; do if onroad; then kill $cp; log "car on - stopped download"; fi; sleep 5; done
    sleep 5
  done
  log "verifying $name"
  if [ "$(sha256sum "$f" | cut -d' ' -f1)" != "$sha" ]; then log "CHECKSUM MISMATCH $name - redownloading"; rm -f "$f"; exec bash "$0" "$SRC"; fi
  wait_offroad
  log "unpacking $name -> $out"
  case "$name" in
    *.zst) if command -v zstd >/dev/null; then nice -n 19 ionice -c3 zstd -q -d -f "$f" -o "$NAV/$out.tmp"
           else nice -n 19 /usr/local/venv/bin/python3 -c "import sys,zstandard; zstandard.ZstdDecompressor().copy_stream(open(sys.argv[1],'rb'), open(sys.argv[2],'wb'))" "$f" "$NAV/$out.tmp"; fi ;;
    *.tar) mkdir -p "$NAV/$out.tmp" && tar -xf "$f" -C "$NAV/$out.tmp" ;;
    *)     cp "$f" "$NAV/$out.tmp" ;;
  esac || { log "unpack failed $name"; exit 1; }
  rm -rf "$NAV/$out.old"; [ -e "$NAV/$out" ] && mv "$NAV/$out" "$NAV/$out.old"
  mv "$NAV/$out.tmp" "$NAV/$out" && rm -rf "$NAV/$out.old" && touch "$NAV/$out.ok" && rm -f "$f"
  log "installed $out"
done < $DL/manifest.txt

# libraries for valhalla_service
if [ -d $NAV/navlib ]; then mkdir -p $NAV/root/lib && cp -f $NAV/navlib/* $NAV/root/lib/; fi
LD_LIBRARY_PATH=$NAV/root/lib ldd $NAV/root/usr/local/bin/valhalla_service | grep -q "not found" && { log "valhalla libs missing"; exit 1; }
# activate: valhalla.json last
cp -f $NAV/valhalla.json.ready $NAV/valhalla.json && log "ALL DONE - navd will start automatically"
