# v0.4.2 — Unsupported single-cycle step

The v0.4.1 supported crawl rehearsal passed GitHub Actions
([run 51455125248](https://github.com/gabrielogungbure/charis-radscout/actions/runs/51455125248))
and the project owner reported a successful local test.

The next experiment uses the existing standing world, detachable support,
original geometry and twelve simulated position interfaces. After the support
is released and the robot settles on four feet, advance each foot 30 mm,
one at a time (RL, FL, RR, FR), with a planned 40 mm lift. First transfer the
body toward the centroid of the three supporting feet; hold the body target
while lifting and placing the swing foot. Advance the body to the centre
of the new footprint at the end. Thirteen smooth stages have a total planned
motion duration of 27 simulated seconds, excluding verification holds.

The planner reads geometry and inertial masses/centres from the expanded
URDF. It calculates the full model COM projection in the nominal planned
world frame and requires 25 mm minimum distance inside the supporting
triangle on lift/place trajectories. All inverse solutions must satisfy
URDF angles and a 1.2 rad/s segment speed limit. This is a quasi-static
position planner, not a force or dynamic feedback balance controller.

## Local GUI test

Close previous simulator instances and extract a fresh revision.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch radscout_control standing.launch.py pose_stream:=true
```

In a second terminal in the same workspace:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=78
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=radscout_standing
ros2 run radscout_control check_step.py
```

Expected marker: `PASS: RadScout unsupported single-cycle step.`
Do not run the old standing acceptance script in the same simulation; it
also releases the support. Start a fresh simulation for every run. No
new apt packages are needed. The headless test is `bash scripts/check_step.sh`.

## Verification

- Verify the original controller interfaces and supported nominal pose,
  release the support once, establish nominal height and all four contacts.
- For each bounded trajectory action, verify successful result, advancing
  feedback with a maximum position error of 0.18 rad and sample independent
  Gazebo body poses (height 0.27–0.44 m, attitude at most 0.22 rad).
- At each raised endpoint, observe floor contact of the three intended
  support feet, estimate swing-foot clearance (at least 20 mm) and COM
  margin (at least 15 mm inside the estimated support triangle).
- Observe four foot contacts after each foot placement and final body
  advance; estimate at least 10 mm forward placement for every foot.
- Require final measured body advance 15–65 mm, lateral drift <= 35 mm,
  final attitude <= 0.12 rad, nominal joint error <= 0.08 rad and a
  subsequent ten-simulated-second stationary observation with contacts, at least five samples, pose sample gaps <= 3 s and no more than 15 mm sampled drift. Pose and joint stamps must both advance with gaps <= 3 s and mutual skew <= 0.25 s. The step test now uses a dedicated 50 Hz, three-dimensional Gazebo OdometryPublisher and one-way ROS 2 bridge rather than repeated command-line pose requests. Frames, normalized quaternion, finite values, freshness and monotonic source timestamps are checked; no gap limit has been relaxed.
- Save the full planned stages and success/failure evidence in JSON.
  On caught runtime failure, cancel an incomplete motion and request
  simulation pause; this is not a hardware stop.

## Limitations

Foot positions and COM are reconstructed from sampled actual simulated
joint feedback and independent Gazebo body pose, not a synchronized external
pose/force measurement. Contact checks are discrete evidence windows, not
continuous force verification. No dynamic balance, slip-free contact,
actuator saturation or disturbance rejection is claimed. A one-cycle step
does not satisfy the full v0.4 continuous one-metre walking gate. This is
simulation research, not hardware or nuclear deployment approval.

## v0.4.2 monitoring correction

The prior CI run [51458545310](https://github.com/gabrielogungbure/charis-radscout/actions/runs/51458545310) passed the unsupported step. The owner subsequently reported the same 32.2 mm body displacement, 0.5 mm lateral drift and nominal joint return, but a 5.952 s pose sampling gap at 10.06 s caused a local failure. The final reported body pose was within the stability bounds; this is an evidence coverage failure, not proof of a fall or of continuous stability. Preserve the original failure and repeat the full test using the new stream. The original standing launch remains unchanged unless pose_stream is explicitly enabled.

## v0.4.2 timestamp-order correction

The first local streamed test rejected a backwards pose timestamp before commanding any motion. Because the report did not include the old and new stamps, the underlying transport or clock cause was not proven. This revision discards only late messages within 0.25 s of the accepted high-water timestamp; discarded packets cannot refresh receipt age or rewind the accepted state. A larger rollback, invalid sample, changed known publisher identity, multiple graph publishers, stale data, or pose/clock disagreement causes failure. The independently subscribed /clock must be fresh and within 0.25 s of pose time. The existing hold gap, joint/pose skew, drift and stability limits are unchanged. Reports include exact timestamp, late/duplicate counts, rollback magnitude and publisher IDs. Stop all prior Gazebo launches before every trial.

## Owner acceptance

The owner subsequently passed the corrected headless test with 32.2 mm body advance, 0.5 mm lateral drift, nominal joint return error 0.0000 rad, 197 pose observations over 10.00 simulated seconds, max pose gap 0.060 s, zero reported late/duplicate pose or clock packets and exact success marker. The owner confirmed the GUI test also worked. Proceed to [the repeated walking checkpoint](REPEATED_WALK_CHECKPOINT.md).
