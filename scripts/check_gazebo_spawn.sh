#!/usr/bin/env bash
# Headless paused-import acceptance; never unpauses or commands motion.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=76
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION="radscout_spawn_ci_$$"
OUT="$ROOT/log/radscout-spawn"
mkdir -p "$OUT"
PID=""
cleanup() {
    rc=$?
    trap - EXIT
    if [ -n "$PID" ]; then
        kill -INT -- "-$PID" 2>/dev/null || true
        for _ in {1..10}; do
            kill -0 -- "-$PID" 2>/dev/null || break
            sleep 1
        done
        kill -TERM -- "-$PID" 2>/dev/null || true
        sleep 1
        kill -KILL -- "-$PID" 2>/dev/null || true
        wait "$PID" 2>/dev/null || true
    fi
    cat "$OUT/launch.log" 2>/dev/null || true
    exit "$rc"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
setsid ros2 launch radscout_gazebo baseline.launch.py gui:=false partition:="$GZ_PARTITION" >"$OUT/launch.log" 2>&1 &
PID=$!
for _ in {1..180}; do
    if grep -Fq 'PASS: RadScout entity present in paused baseline world.' "$OUT/launch.log"; then
        kill -0 "$PID"
        echo 'PASS: headless launch imported RadScout and confirmed paused statistics.'
        exit 0
    fi
    if ! kill -0 "$PID" 2>/dev/null; then
        echo 'FAIL: launch exited before successful import.'
        exit 1
    fi
    sleep 1
done
echo 'FAIL: paused import exceeded acceptance deadline.'
exit 1
