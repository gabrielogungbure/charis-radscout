#!/usr/bin/env bash
# Run a unsupported step without graphics. Always tear down.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=radscout_standing
export PYTHONUNBUFFERED=1
OUT="$ROOT/log/radscout-step-ci"
mkdir -p "$OUT"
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
setsid stdbuf -oL -eL ros2 launch radscout_control standing.launch.py gui:=false pose_stream:=true >"$OUT/launch.log" 2>&1 &
PID=$!
timeout 480s ros2 run radscout_control check_step.py --report-dir "$OUT" | tee "$OUT/acceptance.log"
grep -Fq 'PASS: RadScout unsupported single-cycle step.' "$OUT/acceptance.log"
test -s "$OUT/summary.json"
test -s "$OUT/plan.json"
kill -0 "$PID"
