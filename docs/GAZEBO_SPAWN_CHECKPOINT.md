# v0.2 checkpoint 1 — Paused Gazebo model import

The [v0.1 description](QUADRUPED_CHECKPOINT.md) is the accepted kinematic
visualisation baseline. This checkpoint adds a minimal Gazebo Harmonic world
and verified import mechanism. The original robot description is unchanged.
The world is deliberately paused: we have not designed or activated actuators.

## What is introduced

- `radscout_gazebo`: ament package, a local 6 x 6 m collision ground, lighting,
  Earth gravity (-9.81 m/s²), physics system, scene broadcaster and user commands.
- URDF-to-SDFormat checks: original twelve revolute joints, mass and four
  spherical foot collisions survive conversion, including fixed-link lumping.
- ROS launch starts the world without the run flag and assigns an isolated
  Gazebo partition. A bounded spawner checks paused statistics, imports
  RadScout at a conservative z=0.48 m, and checks entity presence and pause.
- The world explicitly loads a 3D viewport, scene manager, camera controls
  and entity tree. This bypasses an empty saved Gazebo GUI layout without
  editing personal preferences. The GUI deliberately omits motion controls.
- CI checks headless import and attempts GUI plugin loading in a virtual
  display with an empty saved layout; successful plugin-load messages must
  match whether or not they contain ANSI colour formatting. Desktop
  rendering and camera framing are separate local visual checks.

This is not a standing model. Gazebo import does not initialise the twelve
joints to the artificial RViz nominal pose; some knees may start at the
URDF/SDF default before controllers apply a valid configuration. Nothing is
commanding the joints to hold position. If physics is unpaused the robot may
fall. Contact dynamics, actuator initialisation, joint feedback and balance
must be introduced and evaluated at later checkpoints.

The launch resides in the Gazebo package for now, rather than creating an
extra orchestration package before its interfaces are needed.

## Local acceptance

Close the old RViz session. Extract the new revision to a fresh folder, open
a terminal there, and run:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
export ROS_DOMAIN_ID=76
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch radscout_gazebo baseline.launch.py
```

Expect Gazebo to open the flat world and the import process to report
`PASS: RadScout entity present in paused baseline world.` The entity tree
should contain `ground` and `radscout`. If the robot is hard to see, select
it in the entity tree and adjust the camera. **Keep physics paused.** The
project GUI omits the Play button intentionally.
No motion is required for this checkpoint.

In a second terminal (optional):

```bash
source /opt/ros/jazzy/setup.bash
export GZ_PARTITION=radscout_v02
gz model --list
gz topic --echo --topic /world/radscout_baseline/stats -n 1
```

Check the two entities and `paused: true`. Send a screenshot of the world
and model plus terminal error/output if import does not succeed.

If the interface is still blank, check the terminal for GUI plugin or
rendering errors and run the second-terminal entity check above. Do not
delete or reset your global Gazebo preferences.

For a headless equivalent after the build, run
`bash scripts/check_gazebo_spawn.sh`. Exit the GUI launch with Ctrl+C. Do not
run a second instance in the same Gazebo partition.

## Desktop evidence

On 23 December 2026, the project owner supplied a screenshot of the updated
GUI showing RadScout, the collision ground, lighting and the entity tree.
This confirms local visualisation and entity presence. It does not measure
joint feedback, standing balance, dynamic contacts or locomotion. The owner
may adjust the camera for a closer view; physics must stay paused.

## Gate

A passing checkpoint establishes static model conversion, world launch,
entity insertion and pause; it does not establish physical contacts, real-time
factor under motion, feedback or locomotion. Next checkpoints will introduce
joint initialisation and controlled physics under explicit observation.
