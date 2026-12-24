# v0.1 checkpoint 3 — Full quadruped description (visual baseline accepted)

> Historical checkpoint: the angles and positive knee branch below refer to the original model. See [v0.4.8.1](REARWARD_KNEE_CHECKPOINT.md) for the revised geometry.

**Evidence (23 December 2026):** the owner supplied an RViz screenshot
showing the complete connected quadruped in its initial mirrored pose,
the joint-state slider GUI, and Global Status: OK. The preceding
[description commit](https://github.com/gabrielogungbure/charis-radscout/tree/25c5764e92a73b01fe1fba0e6fa7635ccde54c7b82fbe7c758fd200da6168f66)
and [successful workflow](https://github.com/gabrielogungbure/charis-radscout/actions/runs/51419505914)
verify the build, all twelve joint definitions, inertias and nominal foot
symmetry. The screenshot confirms visualisation; it does not document a
full motion sweep or prove physical stability. Complete per-joint motion
testing and physics acceptance remain separate tasks.

The [chassis](CHASSIS_CHECKPOINT.md) and [first-leg](FIRST_LEG_CHECKPOINT.md)
checkpoints were visualised locally. The original reusable leg macro is now
instantiated at all four corners. Validate the full connected tree and joint
motion in RViz before introducing Gazebo physics.

## Configuration

| Leg | Prefix | X mount (m) | Y mount (m) | Nominal hip roll (rad) |
|---|---|---:|---:|---:|
| Front left | fl | +0.17 | +0.125 | +0.12 |
| Front right | fr | +0.17 | -0.125 | -0.12 |
| Rear left | rl | -0.17 | +0.125 | +0.12 |
| Rear right | rr | -0.17 | -0.125 | -0.12 |

Each hip pitch starts at -0.55 rad and each knee at +1.10 rad. The nominal pose
is declared in [nominal_pose.json](../src/radscout_description/config/nominal_pose.json)
and is used by the RViz launch. All four legs use the same 0.20 m thigh and
0.20 m shank, fixed spherical foot and matching visual/collision primitives.
The total assumed model mass is 10.44 kg (5.0 kg torso + four 1.36 kg legs).

CI verifies eighteen links, twelve revolute joints, five fixed joints,
joint axes/limits, finite positive body and leg inertias, geometry origins
and analytic nominal foot symmetry. The initial feet form a rectangle in
the kinematic model. The grid is a visual aid, not a ground-contact test.
No actual stability, collision-free range, torque capacity or gait is
established by this checkpoint.

## Local verification

Stop the previous launch with Ctrl+C. Extract this revision to a fresh folder.
Open a terminal inside the repository root:

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=76
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
colcon build --symlink-install --packages-select radscout_description
source install/setup.bash
xacro "$(ros2 pkg prefix --share radscout_description)/urdf/radscout.urdf.xacro" -o /tmp/radscout_quad.urdf
python3 tests/validate_expanded_description.py /tmp/radscout_quad.urdf
ros2 launch radscout_description display.launch.py
```

Expected: four connected legs in a mirrored crouch-like visual pose. The
joint-state GUI exposes twelve sliders; enlarge or scroll the window to see
all of them. Change one hip roll, pitch and knee on a left and a right leg
and observe only the relevant downstream links. Return them to their nominal
settings listed in the table and nominal pose file, or relaunch to restore them.
These are artificial positions, not hardware or physics feedback.

Optional second-terminal check:

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=76
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 topic echo /joint_states --once
```

Confirm all twelve unique names, no RViz errors, and a connected quadruped.
Capture a screenshot and report any wrong joint axes, overlaps or disconnected
links. Do not claim standing or walking: Gazebo, contact and controller
integration are separate milestones.
