#!/usr/bin/env bash
# Isolated supervised survey; one publisher automates the same drive services as the GUI.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=radscout_standing PYTHONUNBUFFERED=1
export PYTHONPATH="$ROOT/src/radscout_control/scripts:${PYTHONPATH:-}"
GUI="${RADSCOUT_GUI:-false}"
PANEL="${RADSCOUT_PANEL:-$GUI}"
MOBILITY="${RADSCOUT_MOBILITY:-continuous}"
[[ "$MOBILITY" == standard || "$MOBILITY" == continuous || "$MOBILITY" == continuous-baseline || "$MOBILITY" == dynamic || "$MOBILITY" == survey ]] || exit 2
[[ "$GUI" == true || "$GUI" == false ]] || exit 2
[[ "$PANEL" == true || "$PANEL" == false ]] || exit 2
# Report same-user stale simulation processes before starting a test.
python3 - <<'PYCHECK'
import os
from session_guard import conflicts
found=conflicts("/proc","78","radscout_standing",os.getuid())
if found:
    print("RADSCOUT STARTUP BLOCKED: close the old simulation first: "+", ".join(f"PID {pid} ({cmd})" for pid,cmd in found),flush=True)
    raise SystemExit(2)
PYCHECK
if timeout 8s gz service -l | grep -Fxq '/world/radscout_standing/control'; then
    echo "Close the previous RadScout simulation; no unrelated process will be killed." >&2
    exit 2
fi
if [[ -n "${RADSCOUT_REPORT_DIR:-}" ]]; then
    OUT="$RADSCOUT_REPORT_DIR"; mkdir -p "$OUT"
    [[ -z "$(find "$OUT" -mindepth 1 -maxdepth 1 -print -quit)" ]] || { echo "Evidence directory must be empty."; exit 2; }
else
    mkdir -p log/radscout-mission-ci
    OUT="$(mktemp -d "$ROOT/log/radscout-mission-ci/run-XXXXXX")"
fi
echo "Mission evidence: $OUT"
SIM=""
DRIVER=""
cleanup() {
    rc=$?
    trap - EXIT
    if [[ -n "$DRIVER" ]]; then
        kill -TERM -- "-$DRIVER" 2>/dev/null || true
        sleep 1
        kill -KILL -- "-$DRIVER" 2>/dev/null || true
        wait "$DRIVER" 2>/dev/null || true
    fi
    if [[ -n "$SIM" ]]; then
        kill -INT -- "-$SIM" 2>/dev/null || true
        sleep 5
        kill -TERM -- "-$SIM" 2>/dev/null || true
        sleep 1
        kill -KILL -- "-$SIM" 2>/dev/null || true
        wait "$SIM" 2>/dev/null || true
    fi
    if [[ "$rc" != 0 ]]; then tail -120 "$OUT/launch.log" || true; fi
    exit "$rc"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
setsid stdbuf -oL -eL timeout --foreground 1000s ros2 launch radscout_control mission.launch.py mobility:="$MOBILITY" gui:="$GUI" panel:="$PANEL" automated:=true report_dir:="$OUT" >"$OUT/launch.log" 2>&1 &
SIM=$!
if [[ "$MOBILITY" == survey ]]; then
    checker=(scripts/drive_survey_route_test.py "$OUT")
elif [[ "$MOBILITY" == dynamic ]]; then
    checker=(scripts/drive_dynamic_mission_test.py "$OUT")
else
    checker=(scripts/drive_mission_test.py "$OUT" "$MOBILITY")
fi
echo "Starting Gazebo and the automatic mission checker; live simulator details: $OUT/launch.log"
setsid timeout --foreground 950s python3 -B "${checker[@]}" > >(tee "$OUT/driver.log") 2>&1 &
DRIVER=$!
# Fail immediately if launch exits, rather than waiting 170s for ROS telemetry.
# Both process groups belong to this invocation; never kill by process name.
finished=""
if wait -n -p finished "$SIM" "$DRIVER"; then rc=0;else rc=$?;fi
if [[ "$finished" == "$SIM" ]]; then
    echo "FAIL: simulator launch exited before mission qualification (exit $rc)." >&2
    exit 1
elif [[ "$finished" != "$DRIVER" ]]; then
    echo "FAIL: supervisor could not observe child completion (exit $rc)." >&2
    exit 1
fi
DRIVER=""
[[ "$rc" == 0 ]] || exit "$rc"
test -s "$OUT/mission_summary.json"
test ! -e "$OUT/failure.json"
if [[ "$GUI" == true ]]; then
    grep -Fq "MISSION PANEL VISIBLE: read-only" "$OUT/launch.log" || { echo "FAIL: mission dashboard not visible."; exit 1; }
elif [[ "$PANEL" == true ]]; then
    grep -Fq "MISSION PANEL VISIBLE: read-only" "$OUT/launch.log" || {
        echo "FAIL: mission dashboard was requested but no visible window was confirmed." >&2
        exit 1
    }
fi
