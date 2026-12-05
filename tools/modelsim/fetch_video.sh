#!/bin/bash
# fetch_video.sh <route> <seg_from> <seg_to>: comma road+wide video -> dellprox HDD /mnt/hdd/sickopilot/modelsim/video (simlab /data/modelsim/video)
# only while parked; skips segments already there with matching size
set -u
C="ssh -o BatchMode=yes -o ConnectTimeout=6 comma@192.168.68.98"; H="ssh -o BatchMode=yes root@192.168.68.81"
r=$1
for s in $(seq $2 $3); do
  [ "$($C cat /data/params/d/IsOnroad 2>/dev/null)" = "1" ] && { echo "car is driving - stopped"; exit 1; }
  d=/mnt/hdd/sickopilot/modelsim/video/$r--$s
  for f in fcamera.hevc ecamera.hevc; do
    sz=$($C "stat -c %s /data/media/0/realdata/$r--$s/$f 2>/dev/null")
    [ -z "$sz" ] && { echo "$r--$s/$f not on the comma"; continue; }
    [ "$($H "stat -c %s $d/$f 2>/dev/null")" = "$sz" ] && continue
    $C "cat /data/media/0/realdata/$r--$s/$f" | $H "mkdir -p $d && cat > $d/$f.part && [ \$(stat -c %s $d/$f.part) = $sz ] && mv $d/$f.part $d/$f && chown -R 100000:100000 $d" \
      && echo "$r--$s/$f ok" || echo "$r--$s/$f FAILED"
  done
done
