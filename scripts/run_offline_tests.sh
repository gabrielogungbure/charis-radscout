#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
export PYTHONPATH="$ROOT/src/radscout_control:$ROOT/src/radscout_safety:$ROOT/src/radscout_radiation:$ROOT/src/radscout_mission${PYTHONPATH:+:$PYTHONPATH}"
python3 -m unittest discover -s tests -v
