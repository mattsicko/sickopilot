#!/bin/bash
# Desktop UI preview wrapper (matt-HP). Usage: preview.sh list | home | onroad | nav | "Quick Settings" [--scroll N] [--show]
R=$(cd "$(dirname "$0")/../.." && pwd)
export LD_LIBRARY_PATH="$HOME/src/sp-fork-data/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
exec "$R/.venv/bin/python" "$R/tools/local/ui_preview.py" "$@"
