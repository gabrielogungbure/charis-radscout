# v0.5.0 — Startup reliability checkpoint

## Evidence and diagnosis

On 24 December 2026, the reference Ubuntu 24.04 / Jazzy / Harmonic laptop
reported a fatal `joint_state_broadcaster` load failure before the current
Gazebo resource manager finished initialisation. Three earlier `gz sim server`
processes were present; after the owner stopped those servers, the v0.4.9.1
GUI and keyboard teleoperation worked. The owner screenshot showed three
completed cycles, 0.194 m measured world translation and verified standing.
This is evidence of a startup/session conflict, not a failure of gait geometry.

The preceding [teleoperation CI](https://github.com/gabrielogungbure/charis-radscout/actions/runs/51684783145)
passed live headless arming and control. This checkpoint deliberately preserves
the accepted gait, geometry, speed presets and teleoperation command mapping.

## Implementation

- A per-user Linux file lock covers each reserved simulation ROS domain for
  the complete launch process (77 fixture, 78 standing/walking/teleoperation).
- Preflight checks same-user processes in the matching ROS domain or Gazebo
  partition before starting nodes; conflicts are reported with PID. The guard
  does not kill arbitrary software. It does not establish isolation from
  unrelated participants on another user account, or processes hidden by
  operating-system permissions.
- A read-only hardware readiness node waits for the twelve available,
  unclaimed position commands and twenty-four available position/velocity
  state interfaces, using the controller manager's `ListHardwareInterfaces`
  service. A bounded 90-second timeout aborts before spawning controllers.
- The Gazebo launcher and its inherited child process group are supervised
  with bounded INT/TERM/KILL cleanup. A forced kill of the supervisor itself
  cannot guarantee cleanup; the next launch preflight reports observable
  leftover processes. The supervisor does not signal unrelated Gazebo groups.
- The default empty report directory option is omitted from the operator CLI.
- Package version is valid ROS three-component `0.5.0`.

References: [Jazzy controller manager](https://control.ros.org/jazzy/doc/ros2_control/controller_manager/doc/userdoc.html),
[Jazzy controller CLI](https://control.ros.org/jazzy/doc/ros2_control/ros2controlcli/doc/userdoc.html),
[Gazebo Harmonic](https://gazebosim.org/docs/harmonic/).

## Owner acceptance procedure

Extract this revision into a **new** directory and open a new terminal there.
Ensure unrelated old RadScout runs are closed first. Do not run a physical robot.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch radscout_control teleop.launch.py
```

Check terminal output for exclusive launch, hardware readiness and controller
activation. Wait for the panel to enable drive. Enable drive, then hold W for
one or two cycles, release it, and verify standing. Test A and D from the
robot's own frame (+X forward, +Y left). With the teleoperation panel focused,
Up/Left/Down/Right are also aliases for W/A/S/D. Hold to move, release to
stop at cycle end; Space requests a stop. The arrow keys do not adjust speed. Stop and close with Ctrl+C in the
launch terminal. Confirm no RadScout Gazebo server remains, then launch again
without manual process cleanup.

Optional duplicate-session test: with first launch still running, try the same
command in a second sourced terminal. The second should refuse with
`RADSCOUT STARTUP BLOCKED`; the first must continue unaffected. No new drive
commands are needed for this test.

## Acceptance status

Offline unit tests include synthetic stale and unrelated processes, lock
exclusion, readiness with missing or claimed joint interfaces, and supervised
cleanup of a stubborn child process. Live CI includes duplicate-launch
refusal, clean shutdown/relaunch, and the existing teleoperation sequence.
The owner confirmed successful v0.5.0 operation and relaunch on the reference
laptop. The keyboard alias update still requires GUI verification.

This release is simulation-only. Faster gait, continuous velocity tracking,
perception, mapping and the original industrial-style mechanical visual upgrade
are subsequent checkpoints, not claimed functionality.
