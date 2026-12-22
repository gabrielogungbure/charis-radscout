# Charis RadScout v0.1.0

[![Offline tests](https://github.com/gabrielogungbure/charis-radscout/actions/workflows/offline-tests.yml/badge.svg?branch=main&event=push)](https://github.com/gabrielogungbure/charis-radscout/actions/workflows/offline-tests.yml)

[![ROS 2 / Gazebo integration](https://github.com/gabrielogungbure/charis-radscout/actions/workflows/ros-integration.yml/badge.svg?branch=main)](https://github.com/gabrielogungbure/charis-radscout/actions/workflows/ros-integration.yml)

**Simulation-first quadruped robotics software for Physical AI research and remote inspection in nuclear-inspired industrial environments.**

A modular ROS 2 Jazzy / Gazebo Harmonic reference stack for an original 12-actuator quadruped in a fictional industrial inspection hall. The focus is reproducible control, sensor interfaces, supervised missions, and synthetic spatial survey data. 

> **Status:** Initial integration candidate. Offline algorithm and configuration tests pass. ROS 2/Gazebo runtime, dynamic walking, actual ROS launch, sensor rendering, and full survey completion have not yet been tested on Ubuntu 24.04. Do not describe this release as a validated walking robot or deployment-ready system.

## System at a glance

| Layer | Implemented in v0.1 |
| --- | --- |
| Robot | Original Xacro model, four legs, twelve revolute joints, approximate masses/inertias, spherical foot contacts |
| Simulation | Gazebo Sim Harmonic world, rigid-body physics, static mock equipment, LiDAR, IMU, optional RGB camera |
| Control | `gz_ros2_control` position interfaces, joint-state broadcaster, analytic IK, slow crawl gait, rate-limited commands, heuristic tilt compensation |
| State | Gazebo ground-truth odometry adapted to ROS, TF `odom → base_link`, robot state publisher |
| Supervisor | Explicit motion enable, manual/mission arbitration, freshness/tilt/joint checks, simulated stop latch and LiDAR clearance checks |
| Mission | Operator-approved waypoint survey, sampling dwell, simple reactive turn/advance, commanded return to captured starting position, timeout/abort |
| Survey | Fictional dimensionless spatial field, reproducible noise, sampled grid mean, RViz markers, CSV log |
| Visualisation | Gazebo, supplied RViz config, optional experimental SLAM Toolbox launch |
| Tests | 26 offline deterministic tests plus description-validation script and passive ROS topic/controller smoke test |

## Quick start — Ubuntu 24.04

### 1. Requirements

Ubuntu Noble 24.04; ROS 2 Jazzy apt repository; the matching Gazebo Harmonic packages. Standard CPU and integrated graphics may be sufficient for a small world, but Gazebo's GPU LiDAR rendering still requires a functional graphics driver. There are no downloaded models, learned models, API keys or cloud dependencies at runtime.

If ROS apt packages are not yet available, first follow the [official Jazzy installation instructions](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html). Do not install Gazebo Classic for this workspace. The Jazzy `ros-gz` and `gz-ros2-control` packages target matching Gazebo vendor libraries.

### 2. Build

Extract the ZIP (or clone the repository), enter its root, and run:

```bash
cd charis-radscout
chmod +x scripts/*.sh
./scripts/install_ubuntu.sh
```

This installs official distro packages with apt and uses rosdep, then builds the eight ROS packages sequentially with colcon. It may download several gigabytes if ROS is not installed. It does not add third-party repositories or download execution scripts. Review the installer before use and use a normal Ubuntu desktop account; administrative permissions are needed only for package installation.

If dependencies are already installed:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
colcon build --symlink-install --executor sequential
```

### 3. Test the software before moving

```bash
./scripts/run_offline_tests.sh
./scripts/validate_description.sh
./scripts/run_simulation.sh
```

The separate automated integration workflow builds and expands the model on Ubuntu 24.04 and runs a passive, headless simulator acceptance probe. To repeat the automated check locally, stop any existing simulator and run `./scripts/run_integration_test.sh` after building. It writes logs to `log/radscout-integration/`, never enables locomotion, and exits nonzero if the checks fail.

The simulation launch starts Gazebo, spawns the original model, activates the simulated joint controllers, and launches the research nodes. Motion is initially disabled; the standing posture controller still holds or converges toward nominal joint angles. Inspect the robot in Gazebo and wait for it to stand. If it falls, clips the ground or jitters, stop the launch and report the symptom. Do not enable the gait before a stable standing pose is observed.

In a second terminal (repository root):

```bash
./scripts/smoke_test.sh
source scripts/environment.sh
ros2 control list_controllers
ros2 topic echo /radscout/supervisor_status --once
```

The passive smoke test checks the clock, required sensor streams, controller activation, odometry and motion-disabled state. It never commands motion.

### 4. First manual simulation trial

Only with a clear, stable simulated cell and passive smoke test passing:

```bash
source scripts/environment.sh
ros2 service call /radscout/motion_enable std_srvs/srv/SetBool "{data: true}"
ros2 topic pub -r 5 /radscout/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.035}, angular: {z: 0.0}}"
```

Observe the first slow crawl step cycles. Stop the publisher using Ctrl+C and immediately disable motion:

```bash
ros2 service call /radscout/motion_enable std_srvs/srv/SetBool "{data: false}"
```

The command watchdog also clears requested locomotion on missing input. The simulated stop latch freezes the last joint target; it **does not** disconnect real power, guarantee balance or provide safety-rated stopping.

### 5. Supervised fictional survey

After successful standing and manual crawl validation, relaunch with RViz if desired:

```bash
./scripts/run_simulation.sh rviz:=true
```

In terminal 2:

```bash
source scripts/environment.sh
ros2 service call /radscout/mission_mode std_srvs/srv/SetBool "{data: true}"
ros2 service call /radscout/motion_enable std_srvs/srv/SetBool "{data: true}"
ros2 service call /radscout/mission/start std_srvs/srv/Trigger "{}"
ros2 topic echo /radscout/mission/status
```

The mission tracks three waypoints in the mock hall, waits to collect samples at each, and attempts to return to its starting position. A blocked route, stale data, model tilt, fictional threshold or lack of progress may abort it. Autonomous operation is **not verified** until this supervised simulation test succeeds; return is not guaranteed.

To cancel or latch a simulated protective stop:

```bash
ros2 service call /radscout/mission/abort std_srvs/srv/Trigger "{}"
ros2 service call /radscout/motion_enable std_srvs/srv/SetBool "{data: false}"
ros2 service call /radscout/stop std_srvs/srv/Trigger "{}"
```

Reset the simulated stop only once telemetry is valid and the operator has reviewed the situation; this does not re-enable motion:

```bash
ros2 service call /radscout/reset_stop std_srvs/srv/Trigger "{}"
```

### 6. Instrumentation and logs

- `ros2 topic echo /radscout/radiation/sample --once`: synthetic dimensionless index and odom coordinates.
- `ros2 topic echo /radscout/supervisor_status --once`: enable/mode/telemetry readiness.
- `ros2 topic echo /radscout/mission/status --once`: mission state/target.
- `~/.ros/radscout/runs/`: timestamped CSV survey samples and JSONL mission transition logs.
- RViz: robot, scan, ground-truth odometry, sampled field overlay. The colours encode synthetic spatial means; they are **not** measured radiation doses or a certified map.
- ROS bag recording (optional, start after successful bringup): `ros2 bag record /radscout/odom /radscout/imu /radscout/scan /joint_states /radscout/radiation/sample /radscout/mission/status /radscout/supervisor_status`.

### 7. Optional experiments

```bash
./scripts/run_simulation.sh camera:=true
# Or, instead of GUI: EGL support required for GPU lidar
./scripts/run_simulation.sh gui:=false rviz:=true camera:=false
```

Do not run multiple instances in the same domain/partition. For a low-resource laptop, default camera off, RViz off; use one GUI at a time. If no laser arrives, GPU rendering may be unavailable; motion will not enable. Do not bypass the supervisor.

After locomotion works and the TF/scan smoke checks pass, experiment with 2D SLAM:

```bash
source scripts/environment.sh
ros2 launch radscout_bringup mapping.launch.py
```

The included SLAM configuration is optional and unvalidated. Odometry still comes from Gazebo ground truth. There is no independent state estimator or Nav2 route planner yet. The mission layer currently uses a bounded waypoint tracker with simple reactive detours, not complete navigation in unknown layouts.

## Workspace structure

```
src/
  radscout_description/   Xacro and sensor geometry
  radscout_gazebo/        self-contained SDF inspection hall
  radscout_interfaces/    synthetic RadiationSample message
  radscout_control/       IK, gait, ROS position client and TF adapter
  radscout_safety/        supervisor policy and ROS services
  radscout_radiation/     fictional field and sample logger
  radscout_mission/       supervised waypoint survey
  radscout_bringup/       launch, controller/bridge/SLAM configs, RViz
scripts/                  install, launch, environment, validation and tests
tests/                    transport-independent unit/configuration tests
docs/                     design, integration acceptance, development roadmap
```

## What this is not

No physical robot, vendor SDK, real nuclear site map or network connection is present. The gait is open-loop kinematic with limited tilt correction; there is no validated balance estimator, compliant/torque control, contact planning, full obstacle planner, rough terrain capability, radiation detector calibration, dose modelling, or learned AI policy. The fictional survey index is dimensionless. Hardware deployment, radiological decisions and safety-critical operations are outside scope and require independent qualified engineering, safety assessment and regulatory approval.

**Never use this simulation stack to operate real equipment.** The dedicated local ROS domain, localhost-only discovery and Gazebo partition are development isolation aids, not a security or safety boundary.

## Verification status

Run `./scripts/run_offline_tests.sh` for the 26 deterministic tests (Python 3 and PyYAML). All passed in the development environment and in the [GitHub Actions offline workflow](https://github.com/gabrielogungbure/charis-radscout/actions/workflows/offline-tests.yml) on Ubuntu 24.04. Python compilation, XML/YAML parsing and shell syntax checks also passed. The workflow uses the exact triggering commit's archive, avoiding the original checkout failure. The status badge reflects the latest push workflow on `main`; historical failed runs remain visible. Track automated ROS 2 colcon build, Xacro expansion, Gazebo import, live sensor/TF checks and controller activation in the [integration workflow](https://github.com/gabrielogungbure/charis-radscout/actions/workflows/ros-integration.yml). The badge represents that passive gate only. Standing stability, dynamic locomotion and survey success still require supervised acceptance on the target Ubuntu machine. See [validation plan](docs/VALIDATION.md).

## Licence

Charis RadScout is open-source software licensed under the [MIT License](LICENSE). Copyright © 2026 Gabriel Ogungbure. External dependencies retain their respective licences. For development enquiries use the GitHub issue tracker. The package-maintainer email is a placeholder to avoid publishing personal contact details.
