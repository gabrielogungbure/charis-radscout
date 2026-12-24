#!/usr/bin/env bash
# Test genuine Run/Stop services through the same launch file used by the GUI.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=radscout_standing PYTHONUNBUFFERED=1
MODE="${1:-full}"
[[ "$MODE" == full || "$MODE" == stop ]] || exit 2
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/radscout-standing-${UID}.lock"
flock -n 9 || { echo "Another standing/walking trial is running."; exit 2; }
if timeout 8s gz service -l | grep -Fxq '/world/radscout_standing/control'; then
    echo "Close other standing simulation instances."; exit 2
fi
mkdir -p "$ROOT/log/radscout-operator-ci"
OUT="$(mktemp -d "$ROOT/log/radscout-operator-ci/$MODE-XXXXXX")"
echo "Operator evidence directory: $OUT"
SIM=""
cleanup() {
    rc=$?
    trap - EXIT
    for pid in "$SIM"; do
        if [[ -n "$pid" ]]; then
            kill -INT -- "-$pid" 2>/dev/null || true
        fi
    done
    sleep 2
    for pid in "$SIM"; do
        if [[ -n "$pid" ]]; then
            kill -TERM -- "-$pid" 2>/dev/null || true
            sleep 1
            kill -KILL -- "-$pid" 2>/dev/null || true
            wait "$pid" 2>/dev/null || true
        fi
    done
    cat "$OUT/launch.log" || true
    exit "$rc"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
setsid stdbuf -oL -eL timeout --foreground 540s ros2 launch radscout_control walk.launch.py \
    gui:=false panel:=false exit_on_complete:=true report_dir:="$OUT" >"$OUT/launch.log" 2>&1 &
SIM=$!
wait_for_log() {
    for ((i=0;i<120;i++)); do
        grep -Fq "$1" "$OUT/launch.log" && return 0
        kill -0 "$SIM" || return 1
        sleep 1
    done
    echo "Timed out awaiting: $1"; return 1
}
wait_for_log 'READY: waiting for Run command.'
timeout 20s ros2 service call /radscout/walk/run std_srvs/srv/Trigger '{}' | tee "$OUT/run-service.log"
grep -Fq "success=True" "$OUT/run-service.log"
if [[ "$MODE" == stop ]]; then
    wait_for_log 'Cycle 1/8: walking'
    timeout 20s ros2 service call /radscout/walk/stop std_srvs/srv/Trigger '{}' | tee "$OUT/stop-service.log"
    grep -Fq "success=True" "$OUT/stop-service.log"
fi
wait "$SIM"
if [[ "$MODE" == stop ]]; then
    grep -Fq 'PASS: RadScout operator stop and stable hold.' "$OUT/launch.log"
    python3 - "$OUT/summary.json" <<'PY'
import json,sys
d=json.load(open(sys.argv[1]))
assert d["state"]=="STOPPED" and d["cycles_completed"]==1, d["state"]
PY
else
    grep -Fq 'PASS: RadScout bounded 25 cm forward walk.' "$OUT/launch.log"
    python3 - "$OUT/summary.json" <<'PY'
import json,sys
d=json.load(open(sys.argv[1]))
assert d["state"]=="COMPLETE" and d["cycles_completed"]==8
PY
fi
