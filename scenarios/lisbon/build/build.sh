#!/usr/bin/env sh
# Rebuild the committed Lisbon scenario data from OSM and CML open data.
# Usage: build/build.sh [--fetch]   (--fetch downloads fresh raw data first)
set -eu
cd "$(dirname "$0")"
PY="${PYTHON:-python3}"
export PYTHONHASHSEED=0
if [ "${1:-}" = "--fetch" ]; then
    "$PY" fetch_osm.py
    "$PY" fetch_cml_recycling.py
fi
"$PY" build_network.py
"$PY" gateways.py
"$PY" waste_services.py
