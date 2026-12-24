# v0.1 checkpoint 2 — First articulated leg (visual checkpoint accepted)

> Historical checkpoint: the angles and positive knee branch below refer to the original model. See [v0.4.8.1](REARWARD_KNEE_CHECKPOINT.md) for the revised geometry.

**Evidence:** the owner supplied an RViz screenshot on 23 December 2026
showing the connected torso and articulated front-left leg, all three joint
sliders with non-default positions, and Global Status: OK. The
[checkpoint commit](https://github.com/gabrielogungbure/charis-radscout/tree/a821da59f64bb5a4520686b6a76458ba5dfa5b9f8a6d0aca9e19d0d8504d7955)
and [successful CI run](https://github.com/gabrielogungbure/charis-radscout/actions/runs/51416430199)
retain the single-leg model and validation evidence. This is visual evidence,
not a complete motion sweep, contact or balance test. The procedure below is
historical; subsequent work is documented in the [quadruped checkpoint](QUADRUPED_CHECKPOINT.md).

The [chassis checkpoint](CHASSIS_CHECKPOINT.md) was accepted in RViz.
Now inspect the front-left leg, one joint at a time, before creating the
other three legs. This is kinematic visualisation only; it is not Gazebo
physics, locomotion, feedback control or hardware actuation.

## Design

The original torso is retained. The reusable leg macro contains an offset
hip, upper and lower links (0.20 m each), and a fixed spherical foot (radius
0.028 m). The coordinate convention is +X forward, +Y left, +Z up. The
front-left mount is at (0.17, 0.125, 0) m relative to the torso.
Visual and collision primitives match, and physical links use analytic
inertias. Total nominal leg mass is 1.36 kg (0.32 + 0.60 + 0.36 + 0.08).
These are provisional simulation assumptions, not actual actuator ratings
or measured robot properties. Collision compatibility and dynamic stability
must still be assessed under physics.

| Joint | Rotation axis | Limits (rad) | Default visual pose (rad) |
|---|---|---|---|
| fl_hip_roll_joint | Local X | -0.55 to 0.55 | 0.12 |
| fl_hip_pitch_joint | Local Y | -1.20 to 1.00 | -0.55 |
| fl_knee_joint | Local Y | 0.05 to 2.20 | 1.10 |

## Local acceptance

Close the earlier chassis launch with Ctrl+C. Extract the new source to a
separate folder so that no old build artifacts are reused. In the repository
root run:

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=76
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
colcon build --symlink-install --packages-select radscout_description
source install/setup.bash
xacro "$(ros2 pkg prefix --share radscout_description)/urdf/radscout.urdf.xacro" -o /tmp/radscout_leg.urdf
python3 tests/validate_expanded_description.py /tmp/radscout_leg.urdf
ros2 launch radscout_description display.launch.py
```

Expected: RViz shows the torso and one leg; the Joint State Publisher GUI
shows three slider inputs. Move one slider at a time at low increments,
then return it to its initial value. Hip roll moves the leg outward/inward;
hip pitch moves it forward/backward; knee flexion changes the angle
between thigh and shank. The model must remain connected and RViz should
report Global Status: OK. No controller or physics simulation is running.

Optional inspection in a second terminal:

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=76
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 topic echo /joint_states --once
```

Record a screenshot showing the torso, one leg and three sliders. Report any
missing links, axes that move unexpectedly, or RViz errors. GUI slider states
are artificial positions, not sensor measurements. CI evaluates the package,
expanded tree and nominal inertias but does not perform GUI or contact tests.
