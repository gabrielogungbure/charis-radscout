# v0.5.7 — Unsupported diagonal support qualification

The owner confirmed v0.5.4 adaptive walking in Gazebo, including the controlled posture-bias trial (88.8% measured tilt reduction on the reported screen). Both v0.5.4 live CI workflows passed.

v0.5.5 failed both owner and CI trials: FL+RR measured clearance diverged (owner 40.9/8.7 mm, CI 38.7/11.1 mm) as tilt and angular rate grew around the support line. v0.5.6 reduces the planned rise/lower time from 1.5 s to 0.65 s each to limit time exposed to this unstable support state; all acceptance tolerances, including the measured 0.60 s hold, remain unchanged. No new dynamic controller is claimed. Failed hold observations now retain the measured joints and reconstructed feet/COM. v0.5.6 CI still failed at 10.4 mm lower-foot clearance after about 0.52 simulated seconds of measured hold; its rising tilt and gyro trace confirm open-loop timing alone cannot sustain two-leg balance.

**v0.5.7 defines a separate transient qualification, not a pass of the failed sustained goal.** The short diagonal transfer required for a future trot does not require static two-foot standing. Both pairs must demonstrate at least 0.20 s of measured 12–45 mm clearance with ≥5 observations, ≤0.10 s pose gaps, and all existing support, tilt, COM, drift and recovery criteria. A dedicated checker and CI workflow score this goal independently. The original 0.60 s checker remains available as an unresolved research test; do not mark it accepted based on a transient pass.

This isolated trial is the next gate toward trotting. It does **not** command forward travel, dynamic locomotion, or change the existing adaptive teleoperation gait. A diagonal pair of feet forms a line rather than a two-dimensional support polygon; its stability cannot be established by a positive quasi-static triangle margin. This experiment centres the estimated COM on that line, uses slow, small lift commands, and measures whether the simulated robot remains upright. The IMU supervises the attempt; it is not a continuous dynamic balance controller.

## Gazebo GUI owner test

Close every previous RadScout simulation (Ctrl+C in its launch terminal). Extract the new exact commit archive into a fresh workspace. In terminal 1, from that workspace:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch radscout_control diagonal.launch.py
```

Wait until the terminal reports standing controllers active. The world initially has physical support. In terminal 2, from the same workspace:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=radscout_standing
ros2 run radscout_control check_diagonal_pulse.py
```

The checker explicitly releases the support only after the controller, sensor and supported-nominal checks. It verifies a 10-second initial four-foot hold, aligns the COM over FR+RL, lifts FL+RR together, verifies two simulated support contacts and simultaneous clearance for at least 0.20 simulated seconds (pulse only), places both feet and returns to nominal. Then it repeats with FL+RR supporting and FR+RL lifting. A final 10-second four-foot hold finishes the experiment. Observe the two pairs lift in Gazebo; staying near the start point is intentional here. The read-only panel indicates which pair is lifted and the last verified support contacts.

Expected final line, only upon passing all gates:

```text
PASS: RadScout transient diagonal-pair transfer qualification (stationary).
```

If the trial fails after release, the checker requests a simulation pause and records evidence. Do not resume a failed test; stop the launch and start a fresh world for another attempt. The simulation-only acceptance checker shares the stationary balance checker lock. Do not run teleoperation or any other robot-command checker concurrently.

## Acceptance and evidence

- Preflight: all eight stages validate analytical IK, joint limits and ≤0.85 rad/s sampled joint velocity; planned COM line distance ≤1 mm during diagonal lift/lower and projected COM between 20% and 80% along the support segment. Four-foot alignment and recovery retain ≥25 mm planned support margin.
- Planned rise: 25 mm for both swing feet. During the hold, each measured-joint/pose reconstructed sphere clearance above the flat ground must be 12–45 mm, both named support contacts must be fresh, a swing foot must not report fresh positive contact, and the reconstructed support feet must not drift more than 25 mm. Silence alone is **not** used as proof of liftoff; FK-derived clearance is checked independently of the commanded pose. Contact windows are receipt-based evidence, not direct force measurements.
- Diagonal hold: at least five timestamped observations spanning ≥0.20 simulated seconds, gaps ≤0.10 s for the transient checker; the separate sustained test retains ≥0.60 s and ≤0.25 s gaps, estimated COM line distance ≤20 mm and projection within 15–85% of segment, absolute sampled IMU roll/pitch ≤0.10 rad, angular rate ≤0.40 rad/s.
- During trajectory execution the IMU/pose guards and advancing named support-contact guard remain active. Four contacts and reconstruction margin are rechecked after lowering and centring. Native Gazebo model pose verifies ≤25 mm net drift and ≤0.035 rad yaw change after each pair and at completion.
- Final 10-second stable four-foot hold using advancing pose and joint streams and native model pose cross-check. Evidence under `log/radscout-diagonal-pulse/run-*/`: plan, arming records, action pose/IMU samples, hold evidence and result/failure JSON.
- Stage-level action goals still use the accepted simulated position command interfaces. No continuous torque or force control, external disturbance rejection, terrain adaptation, or unsupported translating trot is claimed. The line-distance threshold is an empirical guard, **not** a positive static stability margin.

Existing compact/adaptive teleoperation stays available and unchanged. A standalone CI job tests this trial headlessly; the existing adaptive and balance workflows also rerun. Local offline tests verify both pair paths, IK and rate limits, rejection of missing clearance/contact and invalid hold samples. Live CI and owner confirmation are required before calling this qualification successful.
