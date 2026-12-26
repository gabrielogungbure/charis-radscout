#!/usr/bin/env bash
# Fresh isolated Gazebo instance, exercising the same ROS command API as the panel.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=radscout_standing PYTHONUNBUFFERED=1
export PYTHONPATH="$ROOT/src/radscout_control/scripts:${PYTHONPATH:-}"
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/radscout-standing-${UID}.lock"
flock -n 9 || { echo "Another standing/walking trial is running."; exit 2; }
if timeout 8s gz service -l | grep -Fxq '/world/radscout_standing/control'; then
    echo "Close other standing simulation instances."; exit 2
fi
GAIT="${1:-compact}"
[[ "$GAIT" == compact || "$GAIT" == crawl || "$GAIT" == adaptive ]] || exit 2
QUALIFICATION=false
[[ "$GAIT" != adaptive ]] || QUALIFICATION=true
mkdir -p log/radscout-teleop-ci
if [[ -n "${RADSCOUT_REPORT_DIR:-}" ]]; then
    OUT="$RADSCOUT_REPORT_DIR"
    mkdir -p "$OUT"
    [[ -z "$(find "$OUT" -mindepth 1 -maxdepth 1 -print -quit)" ]] || { echo "Evidence directory must be empty."; exit 2; }
else
    OUT="$(mktemp -d "$ROOT/log/radscout-teleop-ci/run-XXXXXX")"
fi
echo "Teleop CI evidence: $OUT"
SIM=""
cleanup() {
    rc=$?
    trap - EXIT
    if [[ -n "$SIM" ]]; then
        kill -INT -- "-$SIM" 2>/dev/null || true
        sleep 5
        kill -TERM -- "-$SIM" 2>/dev/null || true
        sleep 1
        kill -KILL -- "-$SIM" 2>/dev/null || true
        wait "$SIM" 2>/dev/null || true
    fi
    cat "$OUT/launch.log" || true
    exit "$rc"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
setsid stdbuf -oL -eL timeout --foreground 1250s ros2 launch radscout_control teleop.launch.py gui:=false panel:=false gait:="$GAIT" qualification:="$QUALIFICATION" report_dir:="$OUT" >"$OUT/launch.log" 2>&1 &
SIM=$!
timeout 1200s python3 scripts/drive_teleop_test.py "$OUT" "$GAIT" | tee "$OUT/driver.log"
test ! -e "$OUT/failure.json"
