# v0.4.1 — Analytical inverse kinematics and supported crawl rehearsal

> Historical checkpoint: the angles and positive knee branch below refer to the original model. See [v0.4.8.1](REARWARD_KNEE_CHECKPOINT.md) for the revised geometry.

Dependency: the v0.3 stationary standing repeatability checkpoint passed CI
and the project owner reported passing the local tests. The existing model,
controller configuration and standing experiments are preserved.

## Design

Use the actual expanded URDF dimensions, axes and limits to compute forward
and analytical inverse kinematics for each three-joint leg. Body frame: X
forward, Y left, Z up; the target is the foot sphere centre. Solve the
below-hip, positive-knee branch; reject invalid or unreachable targets instead
of silently clipping joints. The original permanent fixed-base fixture
supports the chassis at 0.60 m. No support is removed during this experiment.

A deterministic crawl schedule (rear-left, front-left, rear-right,
front-right) allows at most one planned swing at a time. Each leg follows
an 80 mm fore/aft sweep and 40 mm lift with an 80% stance duty factor and
six-second cycle. Two cycles, two-second entry and exit transitions, and
50 ms core samples form a 16-second, 243-point plan including the initial
pose. Smoothstep horizontal and sinusoidal-squared vertical profiles avoid
velocity discontinuities at swing boundaries. The controller interpolates
between samples in joint space. The stance path is a body-relative rehearsal
sweep, not a ground-constrained walking controller.

## Local acceptance

Stop previous simulator instances before extracting this revision into a
fresh workspace. From a terminal in that workspace:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch radscout_control fixture.launch.py
```

In a second terminal in the same workspace:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=77
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=radscout_fixture
ros2 run radscout_control check_crawl.py
```

The suspended robot should return to its nominal pose after sequential leg
sweeps. It must **not translate or walk across the floor**. No new apt
packages are required. The acceptance program refuses other fixture domain /
partition settings, checks the fixture world and chassis pose, and verifies
the controller interfaces before sending the bounded trajectory.

- Offline: analytical FK/IK consistency, invalid geometry/target rejection,
  nonoverlapping planned swings, position and velocity bounds.
- Live: nominal starting pose, successful ROS trajectory action and fresh
  feedback from all twelve joints.
- Planned IK residual <= 1e-8 m; planned segment velocity <= 1.5 rad/s and
  <= half the corresponding URDF limit.
- Measured joint tracking error <= 0.15 rad and FK-estimated foot tracking
  error <= 45 mm. Require at least 80 feedback samples spanning at least 12
  simulated seconds with gaps <= 0.8 s.
- Each leg: two measured lifts (20 mm detection, 10 mm reset), at least 25
  mm maximum lift, at least 55 mm fore/aft sweep; return to lowered state.
- Measured nominal return error <= 0.08 rad; permanent anchor pose verified
  before and after the rehearsal.

Expected final line: `PASS: RadScout supported crawl rehearsal.`

The unique report directory contains planned_trajectory.csv, feedback.csv
and summary.json on success (or failure.json when a caught runtime failure
occurs). Do not overwrite evidence. For a headless CI-style test with no
other simulator running, use `bash scripts/check_crawl.sh` after building.
The CI workflow also repeats the previous fixed-base control regression.

## Scope and next gate

The source model dimensions and position interfaces are provisional.
Foot positions are reconstructed from simulated measured joint angles, not
independently observed foot poses or ground contacts. This test does not
demonstrate dynamic stability, contact forces, support-polygon management,
torque, actuator saturation, or locomotion. The next milestone will develop
slow free-standing crawl with explicit weight transfer and balance checks.
No real robot interfaces are present. All limits are simulation research
acceptance criteria, not safety-rated controls.

## Acceptance record

[CI run 51455125248](https://github.com/gabrielogungbure/charis-radscout/actions/runs/51455125248) passed all 38 offline tests and the live crawl rehearsal. All four legs recorded two lifts, 79.8 mm estimated sweep and 37.6 mm estimated peak lift; maximum joint tracking error 0.0740 rad and nominal return error 0.0058 rad. The owner subsequently reported a successful local test; local numeric logs were not supplied.
