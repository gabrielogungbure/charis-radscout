# v0.3 checkpoint 1 — Simulated fixed-base actuator verification

The v0.2 paused import has passed local GUI inspection and both automated
headless import and GUI plugin checks. This checkpoint deliberately separates
joint control from balance. It is not a free-standing robot or a hardware test.

## Architecture

- The accepted original Xacro and nominal pose are reused without modifying
  v0.1/v0.2 geometry. The fixture generator adds a Gazebo simulated hardware
  system with twelve position command and position/velocity state interfaces.
- Before Gazebo starts, the generator converts the enhanced URDF to SDF,
  confirms twelve revolute joints and the control plugin survived conversion,
  adds a fixed world-to-chassis joint at 0.60 m and validates the complete SDF.
- Gazebo runs physics with the body anchored, at the existing 2 ms timestep.
  The controller manager runs at 100 Hz. The 0.10 position gain is a provisional
  simulated position-interface parameter, not a calibrated motor model.
- The joint state broadcaster and joint trajectory controller are loaded by
  the manager spawner. The broadcaster reports actual simulated state on
  `/joint_state_broadcaster/joint_states`. Robot state publisher uses these
  values; no fake joint state publisher is used. A one-way ROS/Gazebo clock bridge
  supplies simulation time. The trajectory action is
  `/fixture_trajectory/follow_joint_trajectory`.
- The fixture uses ROS domain 77, localhost discovery and Gazebo partition
  `radscout_fixture`. Do not mix it with the v0.2 paused world.

## Local test

Close the previous simulation, extract the v0.3 revision to a fresh folder,
and open a terminal at the workspace root. Install the additional packages:

```bash
sudo apt update
sudo apt install ros-jazzy-gz-ros2-control ros-jazzy-ros2-control \
  ros-jazzy-joint-state-broadcaster ros-jazzy-joint-trajectory-controller \
  ros-jazzy-ros-gz-bridge ros-jazzy-robot-state-publisher
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch radscout_control fixture.launch.py
```

The legs are raised above the floor intentionally; the base cannot be released
by this launch. Wait for both controllers to activate. Use a second terminal
in the same workspace folder to run the only prescribed motion experiment:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=77
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=radscout_fixture
ros2 run radscout_control check_fixture.py
```

The runner confirms controller activation, twelve claimed position interfaces,
advancing finite joint position and velocity feedback, and anchored model pose.
It executes three 3-second trajectories: nominal, bounded flexion (roll 0.14,
pitch -0.14 and knee +0.18 rad relative to nominal, with mirrored roll), then
return to nominal. Each action must succeed, endpoint error must not exceed
0.08 rad, each joint must actually move at least 0.06 rad, and the model
must remain within 0.02 m and 0.03 rad of its fixture pose at sampled checks.
The tolerances are provisional acceptance thresholds for simulation only.

Expect `PASS: RadScout fixed-base joint-control acceptance.` in the test
terminal. Send the terminal output and a screenshot. Exit the simulation
with Ctrl+C in its launch terminal. If the test fails, stop and investigate;
do not remove the anchor or manually unpause the original world.

For an automated headless equivalent, build the workspace and run
`bash scripts/check_control_fixture.sh`. The GitHub workflow uses this same
script and preserves diagnostic logs.

## Acceptance evidence — 23 December 2026

The corrected CI run [51430750921](https://github.com/gabrielogungbure/charis-radscout/actions/runs/51430750921)
passed fixed-base control. The project owner subsequently ran the same test
on the reference laptop and reported:

| Metric | Owner's local result |
|---|---:|
| Claimed simulated position interfaces | 12 |
| Maximum nominal error | 0.0000 rad |
| Maximum flexion error | 0.0040 rad |
| Maximum return error | 0.0044 rad |
| Minimum measured joint movement | 0.1369 rad |
| Overall result | PASS |

The owner confirmed that the legs moved and returned. The fixed-base
checkpoint is accepted; independently standing under gravity is the
[next checkpoint](STANDING_CHECKPOINT.md).

## Exit criterion

CI and local joint feedback/motion evidence are required before designing
a free-standing test. These checks do not demonstrate motor torque fidelity,
contact stability, balance, locomotion, real hardware control or nuclear
deployment suitability. The next checkpoint will deal with staged support
removal and measurable standing stability.
