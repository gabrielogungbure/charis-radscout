#!/usr/bin/env bash
# Test genuine Run/Stop/Resume services through the same launch file used by the GUI.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=radscout_standing PYTHONUNBUFFERED=1
MODE="${1:-full}"
PROFILE="${2:-long}"
export PYTHONPATH="$ROOT/src/radscout_control/scripts:${PYTHONPATH:-}"
PROFILE_VALUES="$(python3 -c 'import sys; from walk_profile import get_profile; p=get_profile(sys.argv[1]); print(p.cycles, round(100*p.target_m))' "$PROFILE")"
read -r CYCLES GOAL <<< "$PROFILE_VALUES"
[[ "$MODE" == full || "$MODE" == stop ]] || exit 2
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/radscout-standing-${UID}.lock"
flock -n 9 || { echo "Another standing/walking trial is running."; exit 2; }
if timeout 8s gz service -l | grep -Fxq '/world/radscout_standing/control'; then
    echo "Close other standing simulation instances."; exit 2
fi
mkdir -p "$ROOT/log/radscout-operator-ci"
OUT="$(mktemp -d "$ROOT/log/radscout-operator-ci/$MODE-$PROFILE-XXXXXX")"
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
setsid stdbuf -oL -eL timeout --foreground 720s ros2 launch radscout_control walk.launch.py \
    profile:="$PROFILE" gui:=false panel:=false exit_on_complete:=true report_dir:="$OUT" >"$OUT/launch.log" 2>&1 &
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
    wait_for_log "Cycle 1/$CYCLES: walking"
    timeout 20s ros2 service call /radscout/walk/stop std_srvs/srv/Trigger '{}' | tee "$OUT/stop-service.log"
    grep -Fq "success=True" "$OUT/stop-service.log"
    wait_for_log 'PASS: RadScout operator stop and stable hold.'
    python3 - "$PROFILE" "$OUT/checkpoint-01.json" <<'PYTEST'
import json,sys
from walk_profile import get_profile
p=get_profile(sys.argv[1])
d=json.load(open(sys.argv[2]))
assert d["profile"]==p.__dict__
assert d["state"]=="STOPPED" and d["cycles_completed"]==1, d["state"]
assert p.min_cycle_m<=d["native_world_advance_m"]<=p.max_cycle_m
PYTEST
    timeout 20s ros2 service call /radscout/walk/run std_srvs/srv/Trigger '{}' | tee "$OUT/resume-service.log"
    grep -Fq "success=True" "$OUT/resume-service.log"
    wait_for_log "Cycle 2/$CYCLES: walking"
    timeout 20s ros2 service call /radscout/walk/stop std_srvs/srv/Trigger '{}' | tee "$OUT/second-stop-service.log"
    grep -Fq "success=True" "$OUT/second-stop-service.log"
    for ((i=0;i<150;i++)); do
        [[ "$(grep -Fc 'PASS: RadScout operator stop and stable hold.' "$OUT/launch.log" || true)" -ge 2 ]] && break
        kill -0 "$SIM" || exit 1
        sleep 1
    done
    [[ "$(grep -Fc 'PASS: RadScout operator stop and stable hold.' "$OUT/launch.log" || true)" -eq 2 ]]
    python3 - "$PROFILE" "$OUT/checkpoint-01.json" "$OUT/checkpoint-02.json" <<'PYTEST'
import json,sys
from walk_profile import get_profile
p=get_profile(sys.argv[1])
a,b=[json.load(open(filename)) for filename in sys.argv[2:]]
assert a["profile"]==b["profile"]==p.__dict__
assert b["state"]=="STOPPED" and b["cycles_completed"]==2
assert b["native_world_start_xyz"]==a["native_world_start_xyz"]
assert len(b["holds"])==2
assert b["startup"]["release_attempts"]==a["startup"]["release_attempts"]
assert p.min_cycle_m<=b["native_world_advance_m"]-a["native_world_advance_m"]<=p.max_cycle_m
assert any(c["label"]=="resume after cycle 1" for c in b["world_pose_checks"])
print("PASS: Stop/Resume/Stop without reset; verified additional world travel.")
PYTEST
    # The operator remains resumable. The EXIT trap closes this dedicated trial.
else
    wait "$SIM"
    grep -Fq "PASS: RadScout bounded $GOAL cm forward walk." "$OUT/launch.log"
    python3 - "$PROFILE" "$OUT/summary.json" <<'PYTEST'
import json,sys
from walk_profile import get_profile
p=get_profile(sys.argv[1])
d=json.load(open(sys.argv[2]))
assert d["profile"]==p.__dict__
assert d["state"]=="COMPLETE" and d["cycles_completed"]==p.cycles
assert p.min_full_m<=d["native_world_advance_m"]<=p.max_full_m
assert p.min_full_m<=d["body_advance_m"]<=p.max_full_m
assert len(d["world_pose_checks"])==p.cycles+2
assert all(p.min_cycle_m<=c["native_world_advance_m"]<=p.max_cycle_m for c in d["cycles"])
PYTEST
fi
