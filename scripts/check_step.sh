#!/usr/bin/env bash
# Run the bounded unsupported walking experiment without graphics. Always tear down.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=radscout_standing
export PYTHONUNBUFFERED=1
CYCLES="${1:-1}"
if [[ "$CYCLES" != 1 && "$CYCLES" != 3 ]]; then
    echo "Usage: $0 [1|3]" >&2
    exit 2
fi
# The current world/ROS domain is exclusive to this experiment.
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/radscout-standing-${UID}.lock"
if ! flock -n 9; then
    echo "Another automated standing/walking trial is running." >&2
    exit 2
fi
if timeout 8s gz service -l | grep -Fxq '/world/radscout_standing/control'; then
    echo "Close the existing Gazebo standing simulation before starting a fresh trial." >&2
    exit 2
fi
if [[ "$CYCLES" == 1 ]]; then
    ROOT_OUT="$ROOT/log/radscout-step-ci"
    MARKER='PASS: RadScout unsupported single-cycle step.'
else
    ROOT_OUT="$ROOT/log/radscout-walk-ci"
    MARKER='PASS: RadScout three-cycle unsupported forward walk.'
fi
mkdir -p "$ROOT_OUT"
OUT="$(mktemp -d "$ROOT_OUT/run-XXXXXX")"
echo "Headless evidence directory: $OUT"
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
timeout 720s ros2 run radscout_control check_step.py --cycles "$CYCLES" --report-dir "$OUT" | tee "$OUT/acceptance.log"
grep -Fq "$MARKER" "$OUT/acceptance.log"
test -s "$OUT/summary.json"
test -s "$OUT/plan.json"
kill -0 "$PID"
