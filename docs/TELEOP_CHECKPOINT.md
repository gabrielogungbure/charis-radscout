# v0.4.9 — Interactive teleoperation (simulation only)

The rearward-knee v0.4.8.1 [full CI](https://github.com/gabrielogungbure/charis-radscout/actions/runs/51626537189)
passed. Owner local wide/normal trial: 51.8 cm Gazebo-native travel,
-2.7 mm lateral drift, 8/8 cycles, stable standing verified. This checkpoint
retains the original robot, rearward knee branch and accepted crawl planner.

## Launch

Extract to a fresh workspace, close earlier launches, and in its root run:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch radscout_control teleop.launch.py gui_engine:=ogre
```

Wait for SUPPORTED, click **Enable drive**, then wait for READY (verified
unsupported standing). Hold W/S/A/D in the control panel or hold the
corresponding on-screen buttons. W moves along current body +X, S backs up;
A/D turn left/right. Release to stop after the current cycle, or press
Space/STOP. Observe STOPPED after the ten-simulated-second hold, release
all controls and then hold a new direction. Keep holding the same direction
for repeated cycles; there is no preset course or cycle limit. Use the speed
slider when standing. Do not hide the panel while driving: focus loss sends
zero. The home cross marks the initial location, not a goal. The blue face
is the robot's front.

### Command interface

With panel disabled, exactly one external publisher may use
`/cmd_vel` (geometry_msgs/msg/Twist), in the isolated simulation domain:

```bash
ros2 launch radscout_control teleop.launch.py gui_engine:=ogre panel:=false
```

In another terminal, source the same workspace, then:
```bash
export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=radscout_standing
ros2 service call /radscout/teleop/enable std_srvs/srv/Trigger '{}'
# Inspect READY/neutral and the verified pose in another terminal:
ros2 topic echo /radscout/teleop/telemetry
```

Use a single persistent publisher with the following sequence: publish zero
at 10 Hz until telemetry reports READY or STOPPED with neutral true;
publish an accepted nonzero Twist at 10 Hz to drive; publish zero (or
cease publishing entirely) to initiate controlled stop. Wait for STOPPED,
publish zero again, then send a new direction. Do not switch between
multiple independent CLI publishers; discovery and lease expiry can race.
The CI driver demonstrates a single persistent publisher. Stop service:
`/radscout/teleop/stop` (Trigger). The ROS domain is not a safety boundary.

| Preset | Linear.x magnitude (m/s) | Angular.z magnitude (rad/s) |
|---|---:|---:|
| Slow | 0.002 | 0.004 |
| Normal | 0.0035 | 0.007 |
| Fast | 0.005 | 0.010 |

These are bounded demand selections, quantized to the closest preset,
not exact velocity setpoints. Each translational cycle uses the accepted
60 mm stride; turning uses signed 10-degree cycles. No simultaneous linear
and angular command, lateral translation or continuous dynamic gait.
Values beyond the maximum, nonfinite values and unsupported axes reject
the command. A monotonic wall-time 1 s lease detects missing heartbeats
independently of simulation time. Commands are volatile with queue depth
one; Twist has no sender timestamp. One publisher is required. Multiple
publishers, direction/speed changes, invalid values, zero or stop all latch
a controlled stop. No queued restart is allowed; fresh neutral after
verified standing followed by nonzero input is required.

## Motion and verification

The cycle is planned in a relative body frame, then every measured
stage and endpoint is evaluated in the current native world heading.
Straight motion is projected onto the starting body axes, including
after arbitrary yaw (with wrap-safe heading checks). Each 13-stage
cycle retains all four contact/lift/place checks, the existing 20 mm
clearance and 15 mm measured support margin, 1.2 rad/s joint plan limit,
nominal joint return and per-cycle displacement/heading bounds. Native
Gazebo model pose is independently checked against the streamed pose
and heading at stationary boundaries. No velocity or set-pose actuation
of the robot base. Pose/feedback/contact failure pauses simulation and
records failure without further gait commands. The fixed baseline
6 m square floor remains unchanged; new cycles are permitted within
1.70 m of home, with a 2 m motion guard. Relaunch the trial when the
arena boundary is reached; this is not obstacle avoidance.

A key release or watchdog stop is a **cycle-boundary controlled stop**,
not immediate hardware emergency braking. Depending on phase and speed
it can take the rest of a full crawl cycle plus verification time.
The simulator remains responsive to the operator panel while verification
runs. Existing walk.launch.py fixed courses remain available unchanged.

## Evidence and acceptance

`log/radscout-teleop/run-*/` records plans, cycle JSONL with native
positions, signed yaw and stage/pose evidence, and event JSONL with
verified holds and stop reasons. The panel displays the measured world
path and native checked endpoint, not predicted displacement.

106 offline tests passed in the development environment. The dedicated
GitHub Actions trial publishes genuine ROS Twist messages, checks a
two-cycle uninterrupted forward walk followed by watchdog stop, proves
nonzero commands cannot restart without neutral, explicitly stops a left
turn, verifies forward translation after a turn, reverse and right
turns, and requires ten-second stable holds. The prior full directional
regression workflow remains active. The v0.4.9 [headless acceptance](https://github.com/gabrielogungbure/charis-radscout/actions/runs/51665946754) and [directional regression](https://github.com/gabrielogungbure/charis-radscout/actions/runs/51665946616) passed. The owner GUI startup rejected the initial standing pose. The [arming correction](TELEOP_ARMING_CHECKPOINT.md) addresses release/settle robustness; live and local GUI acceptance of that correction are pending. First local test: Normal speed, W held for
one/two cycles, release, wait STOPPED, A, release, then W to verify new
heading. Repeat with S and D, then use the speed slider.

Next: v0.5.0 licensed Spot model assessment and separately validated
model integration before simulated IMU/LiDAR/camera setup.
