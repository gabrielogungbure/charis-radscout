#!/usr/bin/env bash
# Build once, exercise an automated navigation and inspection, optionally run regression/experimental suites.
set -uo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
GUI=false
FULL=false
EXPERIMENTAL=false
DYNAMIC=false
DRIVE=false
DYNAMIC_MISSION=false
SURVEY=false
for arg in "$@"; do
    case "$arg" in
      --gui) GUI=true ;;
      --dynamic) DYNAMIC=true ;;
      --drive) DRIVE=true ;;
      --dynamic-mission) DYNAMIC_MISSION=true ;;
      --survey) SURVEY=true ;;
      --full) FULL=true ;;
      --experimental) EXPERIMENTAL=true ;;
      --help) echo "Usage: bash scripts/run_acceptance.sh [--gui] [--dynamic] [--drive] [--dynamic-mission] [--survey] [--full] [--experimental]"; exit 0 ;;
      *) echo "Unknown argument: $arg" >&2; exit 2 ;;
    esac
done
mkdir -p log/radscout-acceptance
RUN="$(mktemp -d "$ROOT/log/radscout-acceptance/run-XXXXXX")"
: > "$RUN/steps.tsv"
REQUIRED_FAILURE=0
finish() {
    rc=$?
    trap - EXIT
    python3 - "$RUN" "$rc" <<'PY'
import json,sys
from pathlib import Path
p=Path(sys.argv[1]);rc=int(sys.argv[2])
rows=[]
for line in (p/"steps.tsv").read_text().splitlines():
    label,kind,r=line.split("\t")
    rows.append({"test":label,"classification":kind,"exit_code":int(r),"status":"pass" if r=="0" else "fail"})
summary={"status":"pass" if rc==0 else "fail","exit_code":rc,"tests":rows}
(p/"report.json").write_text(json.dumps(summary,indent=2)+"\n")
print(json.dumps(summary,indent=2))
PY
    tar -czf "$RUN.tar.gz" -C "$(dirname "$RUN")" "$(basename "$RUN")" || { echo "Could not archive evidence." >&2; exit 1; }
    echo "Evidence archive: $RUN.tar.gz"
    exit "$rc"
}
trap finish EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
run_step() {
    label="$1"; kind="$2"; shift 2
    echo "=== $label ($kind) ==="
    "$@" 2>&1 | tee "$RUN/$label.log"
    rc=$?
    printf '%s\t%s\t%s\n' "$label" "$kind" "$rc" >> "$RUN/steps.tsv"
    if [[ "$rc" != 0 ]]; then
        echo "FAIL: $label (exit $rc)"
        if [[ "$kind" == required ]]; then REQUIRED_FAILURE=1; fi
    fi
    return "$rc"
}
[[ -f /opt/ros/jazzy/setup.bash ]] || { echo "ROS 2 Jazzy is required."; exit 2; }
run_step offline required python3 -B -m unittest discover -s tests || exit 1
run_step build required bash -c 'source /opt/ros/jazzy/setup.bash && colcon build --symlink-install' || exit 1
if [[ "$SURVEY" == true ]]; then
    run_step survey required env RADSCOUT_MOBILITY=survey RADSCOUT_REPORT_DIR="$RUN/survey" RADSCOUT_GUI="$GUI" bash scripts/check_mission.sh || true
elif [[ "$DYNAMIC_MISSION" == true ]]; then
    run_step dynamic_mission required env RADSCOUT_MOBILITY=dynamic RADSCOUT_REPORT_DIR="$RUN/dynamic-mission" RADSCOUT_GUI="$GUI" bash scripts/check_mission.sh || true
elif [[ "$DRIVE" == true ]]; then
    run_step dynamic_drive required env RADSCOUT_REPORT_DIR="$RUN/dynamic-drive" RADSCOUT_GUI="$GUI" bash scripts/check_dynamic_drive.sh || true
elif [[ "$DYNAMIC" == true ]]; then
    run_step dynamic required env RADSCOUT_REPORT_DIR="$RUN/dynamic" RADSCOUT_GUI="$GUI" bash scripts/check_dynamic.sh || true
else
    run_step mission required env RADSCOUT_REPORT_DIR="$RUN/mission" RADSCOUT_GUI="$GUI" bash scripts/check_mission.sh || true
fi
if [[ "$FULL" == true ]]; then
    run_step navigation_regression required env RADSCOUT_REPORT_DIR="$RUN/navigation" bash scripts/check_navigation.sh || true
    run_step inspection_regression required env RADSCOUT_REPORT_DIR="$RUN/inspection" bash scripts/check_inspection.sh || true
    run_step compact_regression required env RADSCOUT_REPORT_DIR="$RUN/compact" bash scripts/check_teleop.sh compact || true
    run_step adaptive_regression required env RADSCOUT_REPORT_DIR="$RUN/adaptive" bash scripts/check_teleop.sh adaptive || true
    run_step balance_regression required env RADSCOUT_REPORT_DIR="$RUN/balance" bash scripts/check_balance.sh || true
    run_step diagonal_regression required env RADSCOUT_REPORT_DIR="$RUN/diagonal" bash scripts/check_diagonal_repeated.sh || true
fi
if [[ "$EXPERIMENTAL" == true ]]; then
    run_step wider_diagonal experimental env RADSCOUT_REPORT_DIR="$RUN/wide" bash scripts/check_diagonal_wide.sh || true
fi
exit "$REQUIRED_FAILURE"
