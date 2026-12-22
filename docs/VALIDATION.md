# Verification and staged simulation acceptance

## Verified in development environment (not ROS execution)

26 offline unittest cases for geometry/IK/FK, finite and rate-bounded gait targets, nominal support phase, stop converging to stance, sensor and command watchdogs, command separation, tilt/clock stop latching, laser clearance, survey-dwell-return state transitions using injected poses, timeout/abort paths, synthetic field and grid, controller joint order and XML/YAML structure. Python byte-compilation and shell syntax checks. No ROS Jazzy/Gazebo installed in this environment.

## Automated ROS/Gazebo integration gate

The separate [ROS 2 Jazzy and Gazebo integration workflow](https://github.com/gabrielogungbure/charis-radscout/actions/workflows/ros-integration.yml) builds the eight packages in the official ROS Jazzy Ubuntu Noble image on a GitHub Ubuntu 24.04 runner, expands and imports both camera variants and launches the mock hall using Mesa software rendering. It checks controller activation, live sensor data, TF, fresh simulated telemetry and zero safe velocity while disabled for three simulated seconds. Build, launch and probe logs are retained as workflow artifacts for 14 days. A failure is reported as a failed workflow, not skipped or suppressed.

Run the same no-locomotion integration probe locally after building, with the simulator stopped and an unused local ROS domain:

```bash
./scripts/validate_description.sh
./scripts/run_integration_test.sh
```

This headless trial does not replace GUI observation or G06–G13 acceptance. Consult `log/radscout-integration/` for diagnostics. If headless EGL rendering fails locally, use the documented Gazebo GUI and manual passive smoke test; do not bypass missing sensors.

## Must be verified on Ubuntu 24.04 before claiming integration success

| ID | Test | Acceptance criterion | Status |
|---|---|---|---|
| G01 | Ubuntu packages and colcon | Eight packages built, no missing dependencies | Pending |
| G02 | Xacro expansion | 12 unique actuators, positive link mass/inertia, matching controller interfaces | Pending |
| G03 | Gazebo spawn | Original robot visible; no plugin load/fatal error | Pending |
| G04 | Controller activation | Position controller and joint broadcaster active | Pending |
| G05 | Topic + TF smoke test | Advancing clock, valid joint/IMU/scan/odom/index data; disabled state | Pending |
| G06 | Standing | Remains visibly standing for 30 simulated seconds; no sustained tip/slip/jitter | Pending |
| G07 | Manual crawl | Low-speed command produces stable steps; record observed body motion and tracking error; no fall | Pending |
| G08 | Watchdog | Stop publishing Twist; safe command becomes zero within configured timeout | Pending |
| G09 | Stop latch | Simulated stop holds joint target and rejects re-enable until reset | Pending |
| G10 | Obstacle response | Directional clearance blocks affected command component; no collision | Pending |
| G11 | Survey | Approved route, dwell samples, return within tolerance; abort safely if progress/telemetry fails | Pending |
| G12 | Sensor overlay | RViz sample marker coordinates align with simulated sensor pose; CSV/JSONL files valid | Pending |
| G13 | Optional SLAM | Scan/TF consistency, occupancy map repeatability, map drift assessed | Pending |

For G06–G11 use only the harmless mock world; no hardware or network control. A failed test is an engineering finding, not something to bypass. Start slowly, observe in Gazebo, record logs, and tune gait or model as needed. The acceptance thresholds for initial walking are deliberately conservative research targets, not safety certification. CPU performance, simulator version, rendering and physics can affect outcomes.

## Troubleshooting collection

Capture:
- `lsb_release -a`, `printenv ROS_DISTRO`, `gz sim --versions`
- Build output and launch traceback; `ros2 control list_controllers`
- `ros2 topic list`, `ros2 topic hz /radscout/scan`, `ros2 topic echo /radscout/supervisor_status --once`
- `ros2 run tf2_ros tf2_echo odom base_link`
- Screenshot of Gazebo model, initial pose and any fall/instability

If a sensor missing/stale error blocks motion, fix the sensor bridge/rendering or frame. If standing is unstable, stop and tune model, initial pose, actuator approximation, support geometry and friction. Do not disable checks. For lower-power laptops, keep camera off and RViz optional; headless rendering is graphics-driver-dependent.

## Metrics for later research

Real-time factor, actual odom displacement / requested velocity, attitude deviation, foot slip/contact measurements (future instrumented foot sensors), mission completion fraction, time-to-survey, deviation from waypoint, synthetic sample coverage, failure counts and observed protective responses. Report simulation conditions, software commit, parameter YAML and limitations with any measured results.
