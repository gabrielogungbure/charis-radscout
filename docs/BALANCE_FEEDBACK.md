# v0.5.3 — Four-foot IMU posture recovery

This is the **first closed-loop posture-control checkpoint**, not unsupported dynamic trotting. The previous compact walk and anchored trot remain available unchanged. The new experiment starts supported, verifies the controllers and sensor streams, and only releases the support after the user runs the explicit acceptance checker.

## Test on Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic

Close all previous RadScout launches. From the extracted workspace root, run:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch radscout_control balance.launch.py
```

Gazebo and the read-only posture monitor open. The robot remains supported until the checker is started. In a second terminal in the **same workspace**:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=radscout_standing
ros2 run radscout_control check_balance.py
```

The robot lowers from its support, stands, tilts approximately +3.7° in roll and then uses IMU feedback to return toward level. It repeats for approximately −3.7° of pitch, then holds the final feedback-generated posture for 10 simulated seconds. All four feet are intended to remain planted; this test has no forward-motion target. The panel shows measured roll/pitch, body height, angular rate and **last verified** foot contacts (not continuous contact certainty). The final expected marker is:

```text
PASS: RadScout unsupported four-foot IMU posture recovery.
```

The monitor becomes "Last status only" after the checker exits; this is intentional, not a failure. Ctrl+C the launch and restart before repeating; a second checker on an already released robot is refused. If graphics are unavailable use `ros2 launch radscout_control balance.launch.py gui:=false panel:=false` and the same second-terminal checker. Existing compact teleop can still be used with `ros2 launch radscout_control teleop.launch.py gait:=compact`.

## Feedback architecture

- Gazebo Harmonic IMU system with a zero-offset sensor on the physical converted chassis, ideal 50 Hz IMU data bridged to `/radscout/balance/imu` (`sensor_msgs/msg/Imu`). No added noise or bias; no sensor-fusion algorithm or latency compensation is claimed.
- Source identity, advancing stamp, age, clock/pose skew, quaternion validation and independent body-odometry agreement are checked before use. At stationary endpoints the accelerometer norm and angular rate provide additional plausibility checks.
- The initial orientation command intentionally creates a measurable body posture error. In the recovery loop, the correction is calculated using the measured orientation, `command_next = clip(command + clip(0.75 * (target - measured), ±0.035), ±0.09)`, in radians. Target is level. This is discrete action-boundary feedback, not high-rate torque control or external-disturbance rejection.
- The inverse transform keeps nominal world foot sphere centres fixed relative to a constant body centre. Each 1.5 s quintic transition is sampled at 50 ms, with joint limits, 0.65 rad/s sampled maximum joint speed and 45 mm planned four-foot COM margin. The joint trajectory controller executes the resulting commands; no pose teleportation or artificial external support after release.
- Each action boundary checks fresh named foot-floor contact evidence. The native Gazebo contact route is used only if the ROS contact bridge delivered no messages, following the accepted v0.5.2 policy. During actions the independent pose, IMU freshness, roll/pitch, angular rate, height, translation and trajectory tracking are guarded. Foot displacement and COM are FK estimates, not independently measured slip or contact forces.
- Existing simulation stop-on-failure mechanism pauses the world after release. There is no safety certification or hardware interface.

## Acceptance criteria

| Evidence | Threshold |
|---|---|
| Intentional bias | Measured correct-axis tilt ≥0.040 rad and total tilt ≤0.10 rad |
| Recovery | At most six feedback updates per bias; measured total roll/pitch ≤0.014 rad and ≤30% of the initial error |
| Support | Fresh evidence of all four named ground contacts at each action boundary; estimated support margin ≥35 mm |
| Foot drift | Maximum reconstructed displacement ≤25 mm from initial stance |
| Motion guard | Body height 0.33–0.39 m; roll/pitch and angular rate bounded; lateral/forward drift ≤50 mm from initial native pose |
| Final standing hold | 10 simulated seconds at ≤0.025 rad total roll/pitch, measured joint/pose hold and fresh contacts verified |
| Evidence | Per-run JSON/JSONL with arming, recovery measurements and action samples, hold and summary or failure |

These are **development acceptance limits**, not results measured on the owner's computer. The CI runs the same checker headlessly and retains diagnostics. The seven new offline tests cover exact transforms, controller bounds, feedback dependence, IMU freshness/source/rollback rejection and isolated sensor topology.

Next: use this measured body state in a conservative walking trial with attitude-dependent correction, validate contact changes and disturbance rejection, then develop and qualify diagonal-support dynamic balance. Faster unsupported trot is a separate future gate. No unanchored dynamic trot is included in this version.

## Technical references

- Gazebo Harmonic sensor setup: https://gazebosim.org/docs/harmonic/sensors/
- ROS 2 Jazzy Nav2 Gazebo odometry/IMU bridge example: https://docs.nav2.org/jazzy/configuration_and_development/first_time_robot_setup_guide/odom/setup_odom_gz/
