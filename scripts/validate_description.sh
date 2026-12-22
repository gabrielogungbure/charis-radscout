#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$ROOT/scripts/environment.sh"
work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT
for camera in false true; do
  file="$work/radscout_$camera.urdf"
  xacro "$ROOT/src/radscout_description/urdf/radscout.urdf.xacro" \
    "controller_config:=$ROOT/src/radscout_bringup/config/controllers.yaml" \
    "camera_enabled:=$camera" > "$file"
  python3 - "$file" "$camera" <<'PY'
import math
import sys
import xml.etree.ElementTree as ET

root = ET.parse(sys.argv[1]).getroot()
expected = {f'{leg}_{joint}_joint' for leg in ('fl','fr','rl','rr') for joint in ('hip','thigh','knee')}
actuated = [j.attrib['name'] for j in root.findall('./joint') if j.attrib.get('type') == 'revolute']
interfaces = root.findall('./ros2_control/joint')
assert root.tag == 'robot' and len(actuated) == len(interfaces) == 12
assert expected == set(actuated) == {j.attrib['name'] for j in interfaces}
for joint in interfaces:
    assert joint.find('./command_interface[@name="position"]') is not None
    initial = float(joint.find('./state_interface[@name="position"]/param[@name="initial_value"]').text)
    assert math.isfinite(initial)
    low, high = (float(joint.find(f'./command_interface/param[@name="{key}"]').text)
                 for key in ('min', 'max'))
    assert low <= initial <= high
for link in root.findall('./link'):
    if link.attrib['name'] == 'camera_optical_frame':
        continue
    inertial = link.find('inertial')
    mass = float(inertial.find('mass').attrib['value'])
    inertia = inertial.find('inertia').attrib
    assert math.isfinite(mass) and mass > 0
    assert all(math.isfinite(float(inertia[k])) and float(inertia[k]) > 0 for k in ('ixx','iyy','izz'))
names = {s.attrib['name'] for s in root.findall('./gazebo/sensor')}
assert {'survey_lidar', 'body_imu'}.issubset(names)
assert ('front_camera' in names) == (sys.argv[2] == 'true')
print('PASS: 12 actuators, position interfaces, positive link inertias and sensor configuration.')
PY
  if command -v check_urdf >/dev/null; then check_urdf "$file"; fi
  # Gazebo's real SDFormat importer, not just an XML well-formedness check.
  gz sdf -p "$file" > "$work/radscout_$camera.sdf"
  python3 - "$work/radscout_$camera.sdf" <<'PY'
import sys
import xml.etree.ElementTree as ET
root = ET.parse(sys.argv[1]).getroot()
model = root.find('model')
assert root.tag == 'sdf' and model is not None and model.attrib.get('name') == 'radscout'
assert len([j for j in model.findall('joint') if j.get('type') == 'revolute']) == 12
assert any('GazeboSimROS2ControlPlugin' in p.get('name', '') for p in model.findall('plugin'))
print('PASS: SDFormat conversion preserves the 12 joints and Gazebo control plugin.')
PY
done
gz sdf -k "$ROOT/src/radscout_gazebo/worlds/inspection_hall.sdf"
echo 'PASS: both camera variants and world schema. Runtime integration requires the passive test.'
