#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$ROOT/scripts/environment.sh"
file="$(mktemp --suffix=.urdf)"
trap 'rm -f "$file"' EXIT
xacro "$ROOT/src/radscout_description/urdf/radscout.urdf.xacro" "controller_config:=$ROOT/src/radscout_bringup/config/controllers.yaml" camera_enabled:=false > "$file"
python3 - "$file" <<'PY'
import sys,xml.etree.ElementTree as ET
root=ET.parse(sys.argv[1]).getroot()
expected={f'{leg}_{joint}_joint' for leg in ('fl','fr','rl','rr') for joint in ('hip','thigh','knee')}
actuated={j.attrib['name'] for j in root.findall('./joint') if j.attrib.get('type')=='revolute'}
interfaces={j.attrib['name'] for j in root.findall('./ros2_control/joint')}
assert root.tag=='robot' and expected==actuated==interfaces,(actuated,interfaces)
print('PASS: expanded URDF has 12 revolute joints and matching control interfaces.')
PY
if command -v check_urdf >/dev/null; then check_urdf "$file"; fi
echo 'This validates description expansion only; Gazebo integration requires the smoke test.'
