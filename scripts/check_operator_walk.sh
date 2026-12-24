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
SPEED="${3:-normal}"
[[ "$SPEED" == slow || "$SPEED" == normal || "$SPEED" == fast ]] || exit 2
export PYTHONPATH="$ROOT/src/radscout_control/scripts:${PYTHONPATH:-}"
PROFILE_VALUES="$(python3 -c 'import sys; from walk_profile import get_profile; p=get_profile(sys.argv[1]); print(p.cycles, round(abs(p.heading_target_deg)) if p.turning else round(100*p.target_m), p.motion)' "$PROFILE")"
read -r CYCLES GOAL MOTION <<< "$PROFILE_VALUES"
[[ "$MODE" == full || "$MODE" == stop ]] || exit 2
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/radscout-standing-${UID}.lock"
flock -n 9 || { echo "Another standing/walking trial is running."; exit 2; }
if timeout 8s gz service -l | grep -Fxq '/world/radscout_standing/control'; then
    echo "Close other standing simulation instances."; exit 2
fi
mkdir -p "$ROOT/log/radscout-operator-ci"
OUT="$(mktemp -d "$ROOT/log/radscout-operator-ci/$MODE-$PROFILE-$SPEED-XXXXXX")"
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
    sleep 5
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
    profile:="$PROFILE" speed:="$SPEED" gui:=false panel:=false exit_on_complete:=true report_dir:="$OUT" >"$OUT/launch.log" 2>&1 &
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
if [[ "$MODE" == stop ]]; then
    timeout 20s ros2 service call /radscout/walk/speed/slow std_srvs/srv/Trigger '{}' | tee "$OUT/speed-slow.log"
    grep -Fq "success=True" "$OUT/speed-slow.log"
fi
timeout 20s ros2 service call /radscout/walk/run std_srvs/srv/Trigger '{}' | tee "$OUT/run-service.log"
grep -Fq "success=True" "$OUT/run-service.log"
if [[ "$MODE" == stop ]]; then
    wait_for_log "Cycle 1/$CYCLES: walking (slow)"
    timeout 20s ros2 service call /radscout/walk/speed/fast std_srvs/srv/Trigger '{}' | tee "$OUT/speed-running-reject.log"
    grep -Fq "success=False" "$OUT/speed-running-reject.log"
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
if p.turning:
    import math
    assert math.radians(5)<=d["native_world_turn_rad"]<=math.radians(15)
    assert p.direction*d["signed_heading_change_deg"]>0
else:
    assert p.min_cycle_m<=d["native_world_advance_m"]<=p.max_cycle_m
assert d["cycles"][0]["speed"]=="slow"
assert d["cycles"][0]["active_sim_s"]>0
PYTEST
    timeout 20s ros2 service call /radscout/walk/speed/fast std_srvs/srv/Trigger '{}' | tee "$OUT/speed-fast.log"
    grep -Fq "success=True" "$OUT/speed-fast.log"
    timeout 20s ros2 service call /radscout/walk/run std_srvs/srv/Trigger '{}' | tee "$OUT/resume-service.log"
    grep -Fq "success=True" "$OUT/resume-service.log"
    wait_for_log "Cycle 2/$CYCLES: walking (fast)"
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
assert [c["speed"] for c in b["cycles"]]==["slow","fast"]
assert b["timing"]["active_sim_s"]>a["timing"]["active_sim_s"]
assert b["cycles"][1]["planned_cycle_s"]<b["cycles"][0]["planned_cycle_s"]
assert b["startup"]["release_attempts"]==a["startup"]["release_attempts"]
if p.turning:
    import math
    assert math.radians(5)<=b["native_world_turn_rad"]-a["native_world_turn_rad"]<=math.radians(15)
    assert p.direction*b["signed_heading_change_deg"]>p.direction*a["signed_heading_change_deg"]
else:
    assert p.min_cycle_m<=b["native_world_advance_m"]-a["native_world_advance_m"]<=p.max_cycle_m
assert any(c["label"]=="resume after cycle 1" for c in b["world_pose_checks"])
print("PASS: Stop/Resume/Stop without reset; verified speed change only at stable stop and additional world travel.")
PYTEST
    # The operator remains resumable. The EXIT trap closes this dedicated trial.
else
    wait "$SIM"
    if [[ "$MOTION" == left || "$MOTION" == right ]]; then
        grep -Fq "PASS: RadScout bounded $GOAL degree $MOTION turn." "$OUT/launch.log"
    else
        grep -Fq "PASS: RadScout bounded $GOAL cm $MOTION walk." "$OUT/launch.log"
    fi
    python3 - "$PROFILE" "$OUT/summary.json" "$SPEED" <<'PYTEST'
import json,sys
from walk_profile import get_profile
p=get_profile(sys.argv[1])
d=json.load(open(sys.argv[2]))
assert d["profile"]==p.__dict__
assert d["state"]=="COMPLETE" and d["cycles_completed"]==p.cycles
assert len(d["world_pose_checks"])==p.cycles+2
assert all(c["speed"]==sys.argv[3] and c["active_sim_s"]>0 for c in d["cycles"])
assert d["speed_plans"][sys.argv[3]]["peak_joint_rad_s"]<=1.2
if p.turning:
    import math
    assert math.radians(24)<=d["native_world_turn_rad"]<=math.radians(40)
    assert math.radians(24)<=d["body_turn_rad"]<=math.radians(40)
    assert p.direction*d["signed_heading_change_deg"]>=24
    assert d["centre_drift_m"]<=.065
    assert all(math.radians(5)<=c["native_world_turn_rad"]<=math.radians(15) and c["verified_turn_radps"]>0 for c in d["cycles"])
    assert d["timing"]["verified_avg_degps"]>0
    print(f"PASS: independently measured {p.motion} turn {d['signed_heading_change_deg']:+.2f} degrees; centre offset {d['centre_drift_m']*1000:.1f} mm.")
else:
    assert p.min_full_m<=d["native_world_advance_m"]<=p.max_full_m
    assert p.min_full_m<=d["body_advance_m"]<=p.max_full_m
    assert p.direction*(d["native_world_end_xyz"][0]-d["native_world_start_xyz"][0])>=p.min_full_m
    assert all(p.min_cycle_m<=c["native_world_advance_m"]<=p.max_cycle_m and c["verified_forward_mps"]>0 for c in d["cycles"])
    assert 0<d["timing"]["verified_avg_mps"]
    print(f"PASS: {sys.argv[3]} verified avg course speed {d['timing']['verified_avg_mps']:.5f} m/s; active sim time {d['timing']['active_sim_s']:.2f}s.")
PYTEST
fi
