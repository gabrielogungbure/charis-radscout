#!/usr/bin/env bash
# New dedicated simulated standing world; always tear down its process group.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=radscout_standing PYTHONUNBUFFERED=1
if timeout 8s gz service -l | grep -Fxq '/world/radscout_standing/control'; then
    echo "Close any existing RadScout standing simulation."; exit 2
fi
mkdir -p log/radscout-diagonal-repeated-ci
if [[ -n "${RADSCOUT_REPORT_DIR:-}" ]]; then
    OUT="$RADSCOUT_REPORT_DIR"
    mkdir -p "$OUT"
    [[ -z "$(find "$OUT" -mindepth 1 -maxdepth 1 -print -quit)" ]] || { echo "Evidence directory must be empty."; exit 2; }
else
    OUT="$(mktemp -d "$ROOT/log/radscout-diagonal-repeated-ci/run-XXXXXX")"
fi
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
    cat "$OUT/launch.log" || true
    exit "$rc"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
setsid stdbuf -oL -eL timeout --foreground 510s ros2 launch radscout_control diagonal.launch.py gui:=false panel:=false >"$OUT/launch.log" 2>&1 &
SIM=$!
# Wait for the generated world to appear before invoking the test.
for _ in {1..60}; do
    if timeout 3s gz service -l | grep -Fxq '/world/radscout_standing/control'; then break; fi
    kill -0 "$SIM"
    sleep 1
done
timeout 420s ros2 run radscout_control check_diagonal_repeated.py --report-dir "$OUT" 2>&1 | tee "$OUT/acceptance.log"
grep -Fq 'PASS: RadScout unsupported three-cycle forward diagonal walk.' "$OUT/acceptance.log"
test -s "$OUT/summary.json"
test ! -e "$OUT/failure.json"

grep -Fq '"status": "pass"' "$OUT/cleanup.json"
if grep -Eq 'Exception in thread|Traceback|InvalidHandle' "$OUT/acceptance.log"; then
    echo "Checker emitted an unhandled exception"; exit 1
fi
