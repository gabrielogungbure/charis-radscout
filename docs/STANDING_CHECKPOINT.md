# v0.3 checkpoint 2 — Supported release and short standing trial

Prerequisite: the fixed-base control checkpoint passed CI and the owner's
local motion test on 23 December 2026. All twelve joints moved and returned.
Local max flexion error 0.0040 rad, return error 0.0044 rad, minimum movement
0.1369 rad. See the [accepted control fixture](CONTROL_FIXTURE_CHECKPOINT.md).

## Local and CI acceptance — 23 December 2026

GitHub Actions [run 51437408614](https://github.com/gabrielogungbure/charis-radscout/actions/runs/51437408614)
passed the unsupported 10-second trial. The owner also supplied a screenshot
of the independent stance and terminal output confirming all four foot-floor
contacts, 10 simulated seconds, 13 pose observations, body height
0.3594–0.3594 m and maximum roll/pitch, drift and joint error displayed as
0.0000 at reporting precision. Both local and CI acceptance are recorded.
The next step is the [standing repeatability checkpoint](STANDING_REPEATABILITY_CHECKPOINT.md).

## Design and experiment

Preserve the original geometry and controller setup. A collision-free static
support is attached to the chassis with Harmonic's DetachableJoint system.
The supported robot starts at 0.435 m, above the fully extended foot geometry.
After the nominal pose has been confirmed, the test program sends a single
release message. The robot settles onto the floor under gravity; there is no
permanent fixed world joint or other supporting collision in this world.
Four contact sensors observe the actual spherical foot collisions after
SDFormat fixed-link lumping. There is no gait or balancing policy yet.

The trial checks both controllers and fresh joint feedback before release,
then allows 2 simulated seconds for settling. The short standing observation
requires 10 simulated seconds, at least eight independent model-pose samples,
height in [0.30, 0.40] m, absolute roll/pitch <= 0.12 rad, XY drift <= 0.08 m
and peak nominal joint error <= 0.12 rad at observations. Each of four feet
must report ground contact at both the beginning and end of observation.
Contact observations are not simultaneous continuous force measurements.
A lower transient height guard and tilt/position error guard abort and
request a Gazebo pause on failure.

These provisional limits are simulation-only research criteria, not validated
hardware thresholds. The model uses idealised position interfaces, not
identified actuator torque dynamics. This short level-floor test is not a
claim of robust balance, disturbance rejection or locomotion.

## Local acceptance

Close the fixed-base simulation. Extract the new workspace, then:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch radscout_control standing.launch.py
```

The simulation starts with an elevated, supported chassis. Wait for
controller activation. In a second terminal in the same workspace:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=78
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=radscout_standing
ros2 run radscout_control check_standing.py
```

The test releases the support, checks the four foot contacts at two windows,
and reports measured body height, roll/pitch, translation and joint error.
Expected final marker is `PASS: RadScout unassisted short standing trial.`
If the test fails, stop both terminals and preserve the output. To repeat,
stop and restart the entire standing simulation; do not reattach manually.

Send the terminal output and screenshot. The next acceptance gate is three
60 simulated second standing trials, not walking yet. The existing
`fixture.launch.py` remains the supported fixed-base regression experiment.
Headless verification uses `bash scripts/check_standing.sh`.
