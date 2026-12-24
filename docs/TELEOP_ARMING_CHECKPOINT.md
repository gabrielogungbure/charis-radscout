# v0.4.9.1 — Support release and arming correction

The v0.4.9 [teleoperation CI](https://github.com/gabrielogungbure/charis-radscout/actions/runs/51665946754)
passed six cycles: two forward (64.8 mm each), left +10.75 degrees,
forward Fast (64.5 mm) at the new heading, reverse (65.4 mm), right
-11.16 degrees, and verified steady holds. Its full directional regression
also passed. The owner GUI reached SUPPORTED then reported FAILED —
Unsupported start is not nominal after Enable drive, with zero completed
cycles. The message did not include the failing height, attitude or joint
sample. Support release timing is a plausible cause, not confirmed by
that screenshot alone.

## Correction

The old one-shot Gazebo CLI publisher was short-lived and the settle
timer started independently of measured release. Teleop now uses a
persistent ROS-to-Gazebo Empty bridge, supported by the
[Jazzy ros_gz_bridge mapping](https://github.com/gazebosim/ros_gz/blob/jazzy/ros_gz_bridge/README.md).
The bridge is discovered before enabling. The Gazebo detachable joint
remains unchanged; no forces, base pose edits or reattachment are used.

After explicit Enable, send a detach request and wait for a downward
body transition from supported height 0.435 m. Retry at most five
total requests, only while the body is still within the original
supported-pose tolerance, separated by at least two simulated and
two wall seconds. Never retry once downward release is observed.
After release, check continuous fresh nominal observations for at least
two simulated seconds, with height 0.34–0.38 m, absolute attitude
at most 0.05 rad, joint error at most 0.08 rad, and a stationary
sample window. A transient non-nominal but still guarded pose resets
the window. Excessive tilt/height/joint error, stale or rolled-back
samples or an expired deadline fail closed. The original four-foot
contact gate, native Gazebo pose agreement and ten-simulated-second
stable hold remain mandatory. Gait commands cannot execute during
arming. All existing walking/turning and command bounds remain
unchanged.

## Verification

116 offline tests pass, including delayed release, absent release,
slow simulation, non-nominal height, sparse pose sampling, tilt
recovery, unsafe pose and command interlocks. The new live ROS/Gazebo
CI checks actual settled startup and repeats the full original teleop
sequence. The GUI-specific issue requires local retest.

Local use: launch from a fresh extracted and built workspace as in
[teleoperation](TELEOP_CHECKPOINT.md). Click Enable drive once, wait
for READY while release, settling and the stable hold complete. Do
not press W until READY. If FAILED, retain the simulator and provide
the full terminal line beginning FAIL plus
`log/radscout-teleop/run-*/failure.json`. The startup trace in
`arming.jsonl` contains measured height, attitude, joint error and
detachment attempts. There is no automatic retry of gait commands.

## Packaging correction

The first v0.4.9.1 archive specified a four-component ROS package
version (0.4.9.1), which ament/catkin_pkg rejects. Both CI builds and
the owner build failed at manifest parsing. The project checkpoint
label remains v0.4.9.1; the internal radscout_control manifest is
now valid and monotonic at 0.4.10. The revised archive changes no
motion or arming logic. A repository-wide three-component manifest
regression test runs offline, and CI runs the ROS package parser
before colcon. The corrected live acceptance remains pending.
