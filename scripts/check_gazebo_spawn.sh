#!/usr/bin/env bash
# Paused-import acceptance (headless or GUI); never unpauses or commands motion.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=76
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION="radscout_spawn_ci_$$"
MODE="${1:-headless}"
case "$MODE" in
    headless) GUI=false;;
    gui) GUI=true;;
    *) echo "Usage: $0 [headless|gui]" >&2; exit 2;;
esac
OUT="$ROOT/log/radscout-spawn-$MODE"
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
# Flush child output promptly so polling observes records before shutdown.
export PYTHONUNBUFFERED=1
setsid stdbuf -oL -eL ros2 launch radscout_gazebo baseline.launch.py gui:="$GUI" partition:="$GZ_PARTITION" >"$OUT/launch.log" 2>&1 &
PID=$!
for _ in {1..180}; do
    if grep -Fq 'PASS: RadScout entity present in paused baseline world.' "$OUT/launch.log"; then
        kill -0 "$PID"
        if [ "$MODE" = gui ]; then
            # Loading the window alone does not prove a viewport was added.
            # Gazebo may place ANSI colour sequences inside the plugin name.
            if ! python3 "$ROOT/scripts/check_gui_log.py" "$OUT/launch.log" >"$OUT/gui-check.txt"; then
                sleep 1
                continue
            fi
            cat "$OUT/gui-check.txt"
            sleep 5
            kill -0 "$PID"
            timeout 15s gz topic --echo --topic /world/radscout_baseline/stats -n 1 >"$OUT/stats.txt"
            grep -Eq 'paused: true' "$OUT/stats.txt"
            echo 'PASS: GUI plugins loaded and world remains paused.'
        else
            echo 'PASS: headless launch imported RadScout and confirmed paused statistics.'
        fi
        exit 0
    fi
    if ! kill -0 "$PID" 2>/dev/null; then
        echo 'FAIL: launch exited before successful import.'
        exit 1
    fi
    sleep 1
done
echo 'FAIL: paused import or GUI plugin loading exceeded acceptance deadline.'
if [ "$MODE" = gui ]; then
    cat "$OUT/gui-check.txt" 2>/dev/null || true
fi
exit 1
