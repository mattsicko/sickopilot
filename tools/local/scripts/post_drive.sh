#!/bin/bash
# One command after a drive (car parked, comma on Wi-Fi):  ~/comma3-backup/scripts/post_drive.sh [route...]
C=192.168.68.98; D=$(cd "$(dirname "$0")" && pwd)
echo "== comma: $(ssh comma@$C 'uptime -p; cat /data/params/d/IsOnroad 2>/dev/null | sed "s/1/(ONROAD)/;s/0//"')"
echo "== Wi-Fi crash check (kernel crash dumps; 15:32 = known crash before 2.4 GHz switch):"
ssh comma@$C 'ls -la --time-style=+%F_%T /sys/fs/pstore/ | awk "/dmesg-ramoops/{print \"   \"\$6, \$7}"; sudo grep -aqE "whalGetPendingInterrupts|Root PD crashed" /sys/fs/pstore/console-ramoops-0 && echo "   previous boot ended in the WLAN firmware crash" || echo "   previous boot: no WLAN crash signature"; nmcli -t -f IN-USE,CHAN,SIGNAL dev wifi | grep "^\*" | sed "s/^/   now: /"'
scp -q "$D/post_drive.py" comma@$C:/data/tmp/post_drive.py
ssh comma@$C "cd /data/openpilot && PYTHONPATH=. nice -n 15 /usr/local/venv/bin/python3 /data/tmp/post_drive.py $* 2>&1 | grep -v Warning"
