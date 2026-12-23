# v0.1 checkpoint 1 — Chassis description (accepted)

**Evidence:** the owner supplied an RViz screenshot on 23 December 2026
showing the expected rectangular chassis and Global Status: OK. The matching
[checkpoint commit](https://github.com/gabrielogungbure/charis-radscout/tree/a50783053107396c67210b4f75a888f035ab7f65e5b066db09390ed5425e40ce)
and [successful CI run](https://github.com/gabrielogungbure/charis-radscout/actions/runs/51414466561)
preserve the original model and automated validation evidence. The screenshot
is visual evidence, not a measured performance benchmark or a physics test.

The instructions below apply to the chassis checkpoint commit only. Subsequent
work is documented in the [first-leg checkpoint](FIRST_LEG_CHECKPOINT.md).

This is a deliberately small, original model to establish the ROS package,
Xacro expansion, installed resources and RViz workflow. The feature branch
is not a completed v0.1 release or physics simulation.

## Initial modelling assumptions

| Property | Value |
|---|---|
| Chassis length | 0.48 m |
| Chassis width | 0.24 m |
| Chassis height | 0.12 m |
| Chassis mass | 5.0 kg |
| Root reference | `base_link` |
| Physical torso | `body_link` |
| Joints | One fixed; no actuated joints |

The model uses a uniform box inertia approximation, with diagonal moments
0.030, 0.102 and 0.120 kg·m² about the centre of mass. These are assumed
research parameters, not measured physical robot specifications.

## Local acceptance — Ubuntu 24.04 / ROS 2 Jazzy

Extract the feature-branch source ZIP to a new folder. Open a terminal in the
repository root; do not mix this workspace with the archived prototype.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=76
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
colcon build --symlink-install --packages-select radscout_description
source install/setup.bash
ros2 pkg prefix radscout_description
xacro "$(ros2 pkg prefix --share radscout_description)/urdf/radscout.urdf.xacro" -o /tmp/radscout_chassis.urdf
python3 tests/validate_expanded_description.py /tmp/radscout_chassis.urdf
ros2 launch radscout_description display.launch.py
```

Expected: a successful one-package build; valid expanded URDF; RViz opens and
shows a grey rectangular chassis in the `base_link` frame. The grid is a
visual aid, not a simulated floor. There are no legs, physics, sensors or
motion commands. Exit the launch with Ctrl+C.

If RViz opens but the model is invisible, inspect the RobotModel display
status and confirm the fixed frame is `base_link` and the Description Topic
is `/robot_description`. Report any launch output rather than bypassing
errors.

The description CI verifies package build, Xacro, URDF parser and analytic
inertia; it does not launch the GUI. Local RViz evidence is required before
adding a single leg.
