#!/usr/bin/env bash
# Test genuine Run/Stop/Resume services through the same launch file used by the GUI.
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
    wait_for_log 'PASS: RadScout operator stop and stable hold.'
    python3 - "$OUT/checkpoint-01.json" <<'PYTEST'
import json,sys
d=json.load(open(sys.argv[1]))
assert d["state"]=="STOPPED" and d["cycles_completed"]==1, d["state"]
assert .015<=d["native_world_advance_m"]<=.065
PYTEST
    timeout 20s ros2 service call /radscout/walk/run std_srvs/srv/Trigger '{}' | tee "$OUT/resume-service.log"
    grep -Fq "success=True" "$OUT/resume-service.log"
    wait_for_log 'Cycle 2/8: walking'
    timeout 20s ros2 service call /radscout/walk/stop std_srvs/srv/Trigger '{}' | tee "$OUT/second-stop-service.log"
    grep -Fq "success=True" "$OUT/second-stop-service.log"
    for ((i=0;i<150;i++)); do
        [[ "$(grep -Fc 'PASS: RadScout operator stop and stable hold.' "$OUT/launch.log" || true)" -ge 2 ]] && break
        kill -0 "$SIM" || exit 1
        sleep 1
    done
    [[ "$(grep -Fc 'PASS: RadScout operator stop and stable hold.' "$OUT/launch.log" || true)" -eq 2 ]]
    python3 - "$OUT/checkpoint-01.json" "$OUT/checkpoint-02.json" <<'PYTEST'
import json,sys
a,b=[json.load(open(p)) for p in sys.argv[1:]]
assert b["state"]=="STOPPED" and b["cycles_completed"]==2
assert b["native_world_start_xyz"]==a["native_world_start_xyz"]
assert len(b["holds"])==2
assert b["startup"]["release_attempts"]==a["startup"]["release_attempts"]
assert .015<=b["native_world_advance_m"]-a["native_world_advance_m"]<=.065
assert any(c["label"]=="resume after cycle 1" for c in b["world_pose_checks"])
print("PASS: Stop/Resume/Stop without reset; verified additional world travel.")
PYTEST
    # The operator remains resumable. The EXIT trap closes this dedicated trial.
else
    wait "$SIM"
    grep -Fq 'PASS: RadScout bounded 25 cm forward walk.' "$OUT/launch.log"
    python3 - "$OUT/summary.json" <<'PYTEST'
import json,sys
d=json.load(open(sys.argv[1]))
assert d["state"]=="COMPLETE" and d["cycles_completed"]==8
assert .225<=d["native_world_advance_m"]<=.32
assert len(d["world_pose_checks"])==10
assert all(.015<=c["native_world_advance_m"]<=.065 for c in d["cycles"])
PYTEST
fi
