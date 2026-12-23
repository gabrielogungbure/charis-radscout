#!/usr/bin/env bash
# Run supported standing integration acceptance without graphics. Always tear down.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=radscout_standing
export PYTHONUNBUFFERED=1
DURATION="${1:-10}"
if [[ "$DURATION" != 10 && "$DURATION" != 60 ]]; then
    echo "Usage: $0 [10|60] [report_directory]" >&2
    exit 2
fi
OUT="${2:-$ROOT/log/radscout-standing}"
if [[ "$DURATION" == 60 && $# -ne 2 ]]; then
    echo "A new report directory is required for a 60-second trial." >&2
    exit 2
fi
mkdir -p "$OUT"
OUT="$(cd "$OUT" && pwd)"
if [[ "$DURATION" == 60 && ( -e "$OUT/launch.log" || -e "$OUT/summary.json" || -e "$OUT/samples.csv" ) ]]; then
    echo "Refusing to overwrite trial evidence: $OUT" >&2
    exit 2
fi
# Refuse to start if an existing standing world (including the GUI launch)
# is still running in the dedicated partition.
if timeout 8s gz service -l | grep -Fxq "/world/radscout_standing/control"; then
    echo "Close the existing standing simulation before starting a fresh trial." >&2
    exit 2
fi
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/radscout-standing-${UID}.lock"
if ! flock -n 9; then
    echo "Another automated standing trial is running." >&2
    exit 2
fi
PID=""
cleanup() {
    rc=$?
    trap - EXIT
    if [ -n "$PID" ]; then
        kill -INT -- "-$PID" 2>/dev/null || true
        for _ in {1..10}; do
            kill -0 -- "-$PID" 2>/dev/null || break
            sleep 1
        done
        kill -TERM -- "-$PID" 2>/dev/null || true
        sleep 1
        kill -KILL -- "-$PID" 2>/dev/null || true
        wait "$PID" 2>/dev/null || true
    fi
    cat "$OUT/launch.log" || true
    exit "$rc"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
setsid stdbuf -oL -eL ros2 launch radscout_control standing.launch.py gui:=false >"$OUT/launch.log" 2>&1 &
PID=$!
if [[ "$DURATION" == 60 ]]; then
    timeout 600s ros2 run radscout_control check_standing.py --duration 60 --report-dir "$OUT" | tee "$OUT/acceptance.log"
    grep -Fq 'PASS: RadScout unassisted 60-second standing trial.' "$OUT/acceptance.log"
    test -s "$OUT/summary.json"
    test -s "$OUT/samples.csv"
else
    timeout 300s ros2 run radscout_control check_standing.py | tee "$OUT/acceptance.log"
    grep -Fq 'PASS: RadScout unassisted short standing trial.' "$OUT/acceptance.log"
fi
kill -0 "$PID"
