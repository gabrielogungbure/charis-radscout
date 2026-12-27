#!/usr/bin/env bash
# Explicit isolated simulation qualification, no external motion publishers.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=radscout_standing PYTHONUNBUFFERED=1
GUI="${RADSCOUT_GUI:-false}"
[[ "$GUI" == true || "$GUI" == false ]] || exit 2
if timeout 8s gz service -l | grep -Fxq '/world/radscout_standing/control'; then
    echo "Close any existing RadScout simulation."; exit 2
fi
if [[ -n "${RADSCOUT_REPORT_DIR:-}" ]]; then
    OUT="$RADSCOUT_REPORT_DIR";mkdir -p "$OUT"
    [[ -z "$(find "$OUT" -mindepth 1 -maxdepth 1 -print -quit)" ]] || exit 2
else
    mkdir -p log/radscout-dynamic-ci
    OUT="$(mktemp -d "$ROOT/log/radscout-dynamic-ci/run-XXXXXX")"
fi
echo "Dynamic gait evidence: $OUT"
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
setsid stdbuf -oL -eL timeout --foreground 400s ros2 launch radscout_control dynamic.launch.py gui:="$GUI" panel:="$GUI" >"$OUT/launch.log" 2>&1 &
SIM=$!
for _ in {1..60}; do
    if timeout 3s gz service -l | grep -Fxq '/world/radscout_standing/control'; then break; fi
    kill -0 "$SIM"; sleep 1
done
timeout 320s ros2 run radscout_control check_dynamic.py --report-dir "$OUT" --speed "${RADSCOUT_DYNAMIC_SPEED:-0.055}" 2>&1 | tee "$OUT/acceptance.log"
grep -Fq 'PASS: RadScout continuous dynamic walking qualification.' "$OUT/acceptance.log"
test -s "$OUT/summary.json"
test ! -e "$OUT/failure.json"
grep -Fq '"status": "pass"' "$OUT/cleanup.json"
if grep -Eq 'Exception in thread|Traceback|InvalidHandle' "$OUT/acceptance.log"; then exit 1; fi
