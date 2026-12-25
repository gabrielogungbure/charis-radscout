# v0.5.8 — Unsupported forward diagonal step

The owner confirmed v0.5.7 transient diagonal transfers; all three v0.5.7 CI workflows passed. Sustained two-leg standing remains unresolved (v0.5.5 and v0.5.6 failures); this experiment builds on the separate 0.20 s transient qualification.

## Owner GUI test

Close all existing RadScout launches, extract the exact new commit archive in a fresh workspace, and in terminal 1:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch radscout_control diagonal.launch.py
```

Wait until standing controllers are active. In terminal 2, in the same extracted workspace:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=radscout_standing
ros2 run radscout_control check_diagonal_forward.py
```

The robot stands unsupported for 10 simulated seconds, centres the COM above the first diagonal support, advances the two opposite swing feet by 20 mm while lifting them 25 mm, checks both clearances for at least 0.20 simulated s, places both feet, and recovers four-foot support. It moves the body toward the intermediate stance before repeating with the other diagonal pair. Final body target is +20 mm world X, all four feet have advanced, and the robot returns to nominal joint angles and verifies another ten-second stationary hold. This is deliberately a tiny, one-cycle movement, not continuous trotting or a speed benchmark. The read-only panel shows measured world X and the planned travel.

Expected final result only if all acceptance gates pass:

```text
PASS: RadScout unsupported single-cycle forward diagonal step.
```

The independent Gazebo model displacement, estimated foot advances, named contact evidence, IMU, pose and action samples are stored in log/radscout-diagonal-forward/run-*/. On error the checker requests simulator pause; stop the launch and restart a fresh world. Do not run concurrent motion checkers.

## Controls and verification

- Forward-only 20 mm cycle, no change to existing gait controllers, geometry, dynamics, contact sensor or physics configuration.
- Preflight solves IK and COM line centring sample-by-sample, maintains ≥25 mm four-foot planned support margin, ≤1 mm projected COM line error while lifting/lowering, original ≤0.85 rad/s rate limit and all URDF joint limits. Both pairs return to four-foot stance; final joint angles equal nominal.
- Keep original transient hold requirement ≥0.20 sim s, ≥5 measured samples, ≤0.10 s pose gaps, estimated clearance 12–45 mm for BOTH swing feet, fresh named support contacts, measured IMU tilt ≤0.10 rad and gyro magnitude ≤0.40 rad/s in the hold; support-foot drift tightened to 12 mm for this small translation. Absence of messages alone never proves lift.
- Each pair is compared against its own measured pre-align foot reference. On placement, both reconstructed foot advances must independently be 12–35 mm, lateral placement ≤12 mm, support-foot drift ≤12 mm and all four contacts observed. Feet/COM are reconstructed from independent body pose and measured joints, not direct force or foot-position sensors.
- Recovered poses must stay near planned intermediate and final body targets. Final native model displacement from initial pose must be +12–35 mm X, |Y| ≤12 mm, |height change| ≤15 mm and |yaw change| ≤0.035 rad; all four reconstructed feet must finish 12–35 mm ahead of initial positions with limited lateral drift. Native measurements are independently cross-checked against timestamped Gazebo odometry before and after each query. Initial and final 10-second hold required.
- Position-control only, no claimed dynamic balance, continuous gait, true torque control or sustained two-leg hold.
- Previous stationary pulse, balance and teleoperation checks preserved and rerun in CI. Live forward acceptance required before repeat-cycle or longer/faster variants.
