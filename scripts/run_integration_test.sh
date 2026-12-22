#!/usr/bin/env bash
# Run only in an isolated, empty ROS domain. Never enables locomotion.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="${1:-$ROOT/log/radscout-integration}"
mkdir -p "$OUT"
OUT="$(cd "$OUT" && pwd)"
source "$ROOT/scripts/environment.sh"
# Keep simulator diagnostics with the integration report.
export ROS_LOG_DIR="$OUT/ros"
mkdir -p "$ROS_LOG_DIR"
export RADSCOUT_GZ_PARTITION="radscout_ci_${USER:-local}_$$"
export GZ_PARTITION="$RADSCOUT_GZ_PARTITION"
export RADSCOUT_SIM_DOMAIN_ID="${RADSCOUT_SIM_DOMAIN_ID:-76}"
export ROS_DOMAIN_ID="$RADSCOUT_SIM_DOMAIN_ID"
PID=""
cleanup() {
  rc=$?
  trap - EXIT
  if [ -n "$PID" ]; then
    if kill -0 -- "-$PID" 2>/dev/null; then
      kill -INT -- "-$PID" 2>/dev/null || true
      for _ in {1..15}; do
        kill -0 -- "-$PID" 2>/dev/null || break
        sleep 1
      done
      kill -TERM -- "-$PID" 2>/dev/null || true
      for _ in {1..3}; do
        kill -0 -- "-$PID" 2>/dev/null || break
        sleep 1
      done
      kill -KILL -- "-$PID" 2>/dev/null || true
    fi
    wait "$PID" 2>/dev/null || true
  fi
  if [ "$rc" -ne 0 ]; then
    printf '\nIntegration failed. Simulator log tail:\n'
    tail -n 160 "$OUT/launch.log" 2>/dev/null || true
  fi
  printf '\nIntegration diagnostics: %s\n' "$OUT"
  exit "$rc"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
# Spawn a separate process group for reliable simulator shutdown.
setsid bash "$ROOT/scripts/run_simulation.sh" gui:=false camera:=false rviz:=false >"$OUT/launch.log" 2>&1 &
PID=$!
python3 "$ROOT/scripts/smoke_test.py" --timeout 240 --hold-seconds 3 | tee "$OUT/smoke-test.log"
kill -0 "$PID"
echo 'PASS: passive integration conditions held for at least 3 simulated seconds; locomotion not tested.'
