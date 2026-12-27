#!/usr/bin/env bash
# Run under xvfb-run when no real display exists. Only the GUI owns the command topic.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=radscout_standing PYTHONUNBUFFERED=1
export PYTHONPATH="$ROOT/src/radscout_control/scripts:${PYTHONPATH:-}"
OUT="${1:-$ROOT/log/dynamic-gui}"
mkdir -p "$OUT"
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
    tail -60 "$OUT/launch.log" || true
    exit "$rc"
}
trap cleanup EXIT
setsid stdbuf -oL -eL timeout --foreground 400s ros2 launch radscout_control dynamic_drive.launch.py gui:=false panel:=true report_dir:="$OUT" >"$OUT/launch.log" 2>&1 &
SIM=$!
# Report a failed launch immediately, rather than waiting on absent telemetry.
for _ in {1..100}; do
    if grep -Fq 'SUPPORTED — waiting for Enable drive.' "$OUT/launch.log"; then break; fi
    if ! kill -0 "$SIM" 2>/dev/null; then echo "Dynamic launch exited before readiness";exit 1;fi
    sleep 1
done
grep -Fq 'SUPPORTED — waiting for Enable drive.' "$OUT/launch.log"
timeout 360s python3 scripts/test_dynamic_gui.py "$OUT" | tee "$OUT/gui.log"
test -s "$OUT/gui_summary.json"
test ! -e "$OUT/failure.json"
