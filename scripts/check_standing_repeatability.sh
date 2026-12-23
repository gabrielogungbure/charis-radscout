#!/usr/bin/env bash
# Run three independent 60-s trials, each with a freshly launched simulator.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
mkdir -p "$ROOT/log/radscout-repeatability"
OUT="$(mktemp -d "$ROOT/log/radscout-repeatability/run-$(date +%Y%m%d-%H%M%S)-XXXXXX")"
echo "Standing evidence directory: $OUT"
for trial in 01 02 03; do
    echo "=== Independent standing trial $trial of 03 ==="
    if ! bash scripts/check_standing.sh 60 "$OUT/trial_$trial"; then
        echo "FAIL: standing trial $trial; evidence retained in $OUT"
        exit 1
    fi
done
python3 scripts/summarise_standing.py "$OUT"
echo "Evidence retained in $OUT"
