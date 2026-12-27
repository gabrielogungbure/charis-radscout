#!/usr/bin/env bash
# Actual GUI window verification, no walking. Requires X11 or xvfb-run.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=radscout_standing PYTHONUNBUFFERED=1
[[ -n "${DISPLAY:-}" ]] || { echo "X11 DISPLAY required (CI uses xvfb-run)."; exit 2; }
MODE="${1:-interactive}"
case "$MODE" in interactive) AUTOMATED=false;; read-only) AUTOMATED=true;; *) exit 2;; esac
if timeout 8s gz service -l | grep -Fxq '/world/radscout_standing/control'; then
    echo "Close previous RadScout simulation first." >&2
    exit 2
fi
mkdir -p log/radscout-mission-gui
OUT="$(mktemp -d "$ROOT/log/radscout-mission-gui/run-XXXXXX")"
echo "GUI smoke evidence: $OUT"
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
    if [[ "$rc" != 0 ]]; then tail -100 "$OUT/launch.log" || true; fi
    exit "$rc"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
setsid stdbuf -oL -eL timeout --foreground 250s ros2 launch radscout_control mission.launch.py gui:=false panel:=true automated:="$AUTOMATED" report_dir:="$OUT" >"$OUT/launch.log" 2>&1 &
SIM=$!
timeout 220s python3 -B scripts/test_mission_gui.py "$MODE" | tee "$OUT/gui.log"
grep -Fq "MISSION PANEL VISIBLE: $MODE" "$OUT/launch.log"
test ! -e "$OUT/failure.json"
