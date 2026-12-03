#!/bin/bash
# Deploy offline navigation CODE to the comma (run on matt-HP, car OFF). Data is pulled separately by nav_fetch.sh.
#   ./deploy_nav.sh            check + deploy code, back up originals, enable map flag, start data download
#   ./deploy_nav.sh --check    only verify the device files match the expected bases
#   ./deploy_nav.sh --undo     restore every original file (keeps Quick Settings as it was before nav)
# Reboot the comma afterwards to load the new UI. navd starts by itself once /data/nav/valhalla.json exists.
set -euo pipefail
C=${COMMA:-192.168.68.98}; D=$(cd "$(dirname "$0")" && pwd); OP=/data/openpilot; BK=/data/panda_fw/nav-orig
SRV=${SRV:-http://192.168.68.81:8099}

if [ "$(ssh comma@$C 'cat /data/params/d/IsOnroad 2>/dev/null')" = "1" ]; then echo "car is ONROAD - aborting"; exit 1; fi

if [ "${1:-}" = "--undo" ]; then
  ssh comma@$C "set -e; cd $BK; find . -type f | while read f; do cp -f \"\$f\" \"$OP/\${f#./}\"; echo restored \${f#./}; done;
    rm -rf $OP/sunnypilot/navd/navd.py $OP/sunnypilot/navd/navcore.py $OP/sunnypilot/navd/geocode.py $OP/sunnypilot/navd/geo_common.py \
           $OP/sunnypilot/navd/web $OP/sunnypilot/navd/__init__.py $OP/selfdrive/ui/sunnypilot/onroad/nav_map.py; echo 'removed nav files - reboot'"
  exit 0
fi

bad=0
while read -r p new bases; do
  cur=$(ssh comma@$C "md5sum < $OP/$p 2>/dev/null | cut -c1-32 || true")
  if [ -z "$cur" ] && [ "$bases" = NEW ]; then st="new file"
  elif [ "$cur" = "$new" ]; then st="already deployed"
  elif [ "$bases" != NEW ] && echo ",$bases," | grep -q ",$cur,"; then st="ok (expected base)"
  else st="UNEXPECTED ($cur)"; bad=1; fi
  printf "  %-58s %s\n" "$p" "$st"
done < "$D/MANIFEST"
[ $bad = 0 ] || { echo "device files differ from what this patch expects - aborting (nothing changed)"; exit 1; }
[ "${1:-}" = "--check" ] && exit 0

# back up originals once, copy files, syntax-check on device
ssh comma@$C "mkdir -p $BK"
while read -r p new bases; do
  [ "$bases" = NEW ] && continue
  ssh comma@$C "[ -f $BK/$p ] || { mkdir -p \$(dirname $BK/$p) && cp $OP/$p $BK/$p; }"
done < "$D/MANIFEST"
(cd "$D/files" && tar -cf - .) | ssh comma@$C "tar -xf - -C $OP"
ssh comma@$C "cd $OP && /usr/local/venv/bin/python3 -m py_compile \$(awk '/\.py /{print \$1}' <<'EOF'
$(cat "$D/MANIFEST")
EOF
) && echo 'code deployed + compiles'"
ssh comma@$C "touch /data/panda_fw/nav_map_enabled; mkdir -p /data/nav"
scp -q "$D/../nav_fetch.sh" comma@$C:/data/nav/nav_fetch.sh
ssh comma@$C "pgrep -f '^bash /data/nav/nav_fetch.sh' >/dev/null && echo 'data download already running' || { setsid nohup bash /data/nav/nav_fetch.sh $SRV >> /data/nav/install.log 2>&1 < /dev/null & echo 'data download started (tail /data/nav/install.log)'; }"
echo "Now reboot the comma to load the new UI (navd starts by itself when the data finishes)."
