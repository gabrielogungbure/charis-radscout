#!/usr/bin/env bash
# Combined headless operator acceptance; exercise the same command protocol as the UI.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=radscout_standing PYTHONUNBUFFERED=1
export PYTHONPATH="$ROOT/src/radscout_control/scripts:${PYTHONPATH:-}"
if timeout 8s gz service -l | grep -Fxq '/world/radscout_standing/control'; then
    echo "Close existing RadScout simulations.";exit 2
fi
GUI="${RADSCOUT_GUI:-false}"
OUT="${RADSCOUT_REPORT_DIR:-}"
if [[ -z "$OUT" ]];then mkdir -p log/radscout-dynamic-drive-ci;OUT="$(mktemp -d "$ROOT/log/radscout-dynamic-drive-ci/run-XXXXXX")";else mkdir -p "$OUT";fi
[[ -z "$(find "$OUT" -mindepth 1 -maxdepth 1 -print -quit)" ]] || exit 2
SIM=""
cleanup(){
    rc=$?;trap - EXIT
    if [[ -n "$SIM" ]];then
        kill -INT -- "-$SIM" 2>/dev/null || true
        sleep 6
        kill -TERM -- "-$SIM" 2>/dev/null || true
        sleep 1
        kill -KILL -- "-$SIM" 2>/dev/null || true
        wait "$SIM" 2>/dev/null || true
    fi
    if [[ "$rc" != 0 ]];then tail -80 "$OUT/launch.log" || true;fi
    exit "$rc"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
setsid stdbuf -oL -eL timeout --foreground 900s ros2 launch radscout_control dynamic_drive.launch.py gui:="$GUI" panel:=false report_dir:="$OUT" >"$OUT/launch.log" 2>&1 &
SIM=$!
# Report a failed launch immediately, rather than waiting on absent telemetry.
for _ in {1..100}; do
    if grep -Fq 'SUPPORTED — waiting for Enable drive.' "$OUT/launch.log"; then break; fi
    if ! kill -0 "$SIM" 2>/dev/null; then echo "Dynamic launch exited before readiness";exit 1;fi
    sleep 1
done
grep -Fq 'SUPPORTED — waiting for Enable drive.' "$OUT/launch.log"
timeout 850s python3 scripts/drive_dynamic_test.py "$OUT" "${RADSCOUT_DRIVE_CASES:-all}" | tee "$OUT/driver.log"
test -s "$OUT/driver_summary.json"
test ! -e "$OUT/failure.json"
grep -Fq 'PASS: interactive dynamic drive' "$OUT/driver.log"
