#!/bin/bash
# on simlab: run_sim.sh <script> <route> -- one sim (env vars pass through)
cd /opt/sp
ROAD_AHEAD_PATH=sunnypilot/selfdrive/controls/lib/road_ahead.py MAP_CURVE_PATH=sunnypilot/selfdrive/controls/lib/smart_cruise_control/map_curve.py PYTHONPATH=. /opt/venv312/bin/python /opt/scripts/$1 /opt/sp /data/logs/$2--*/rlog.zst 2>&1 | grep -vi warn
