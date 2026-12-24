#!/usr/bin/env bash
# No drive commands: test a duplicate launch and normal same-domain relaunch.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=radscout_standing
export PYTHONPATH="$ROOT/src/radscout_control/scripts:${PYTHONPATH:-}"
mkdir -p log/radscout-startup
OUT="$(mktemp -d "$ROOT/log/radscout-startup/run-XXXXXX")"
PID=""
stop_launch() {
    if [[ -n "$PID" ]]; then
        kill -INT -- "-$PID" 2>/dev/null || true
        for _ in {1..15}; do
            kill -0 "$PID" 2>/dev/null || break
            sleep 1
        done
        if kill -0 "$PID" 2>/dev/null; then
            echo "FAIL: launch did not exit after interrupt."
            kill -TERM -- "-$PID" 2>/dev/null || true
            sleep 5
            kill -KILL -- "-$PID" 2>/dev/null || true
            wait "$PID" || true
            PID=""
            return 1
        fi
        wait "$PID" || true
        PID=""
    fi
}
cleanup() {
    rc=$?
    trap - EXIT
    stop_launch || true
    cat "$OUT"/*.log || true
    exit "$rc"
}
trap cleanup EXIT
start_launch() {
    local attempt="$1"
    setsid ros2 launch radscout_control teleop.launch.py gui:=false panel:=false report_dir:="$OUT/$attempt" >"$OUT/$attempt.log" 2>&1 &
    PID=$!
    for _ in {1..140}; do
        if grep -Fq 'SUPPORTED: waiting for Enable drive.' "$OUT/$attempt.log"; then
            grep -Fq 'PASS: simulated hardware ready;' "$OUT/$attempt.log"
            grep -Fq 'PASS: exclusive RadScout launch;' "$OUT/$attempt.log"
            return
        fi
        kill -0 "$PID" || break
        sleep 1
    done
    echo "FAIL: launch $attempt never became supported."
    return 1
}
start_launch first
timeout 20s ros2 launch radscout_control teleop.launch.py gui:=false panel:=false >"$OUT/duplicate.log" 2>&1 || true
grep -Fq 'RADSCOUT STARTUP BLOCKED: another launch owns ROS domain 78' "$OUT/duplicate.log"
kill -0 "$PID"
stop_launch
python3 - <<'PY'
from session_guard import conflicts
import os
assert not conflicts("/proc","78","radscout_standing",os.getuid()), "Old simulation processes remain"
PY
start_launch second
stop_launch
python3 - <<'PY'
from session_guard import conflicts
import os
assert not conflicts("/proc","78","radscout_standing",os.getuid()), "Relaunched simulation processes remain"
PY
echo "PASS: duplicate refused, existing launch retained, clean shutdown and same-domain restart."
