# v0.5.1 — Curved locomotion

## Owner controls

Focus the RadScout teleoperation panel in Gazebo. Enable drive after the
supported startup checks. Single keys and the speed slider work as before.

| Hold either pair | Body-relative command |
|---|---|
| W+A or Up+Left | Forward with positive (left) yaw |
| W+D or Up+Right | Forward with negative (right) yaw |
| S+A or Down+Left | Reverse with positive (left) yaw |
| S+D or Down+Right | Reverse with negative (right) yaw |

When reversing, left/right still mean the yaw of the blue front face, not
a direction on the screen. These are curved trajectories, not fixed-heading
sideways or diagonal strafing. Holding two aliases of the same direction is
one command. Opposing translation or yaw keys produce neutral and stop.

A compatible same-speed chord can add or remove one axis of the running
command. It takes effect after the current validated gait cycle completes.
If one key is released while the other is held, the remaining request takes
effect at the next cycle boundary. Release all direction keys or press Space
to stop at the cycle boundary followed by verified standing. Incompatible
direction/speed changes and command timeout retain the verified-stop and
neutral-rearm behaviour. Changes are not instantaneous.

## Plan and measured acceptance

For the signed 45 mm path length `s` and signed 7 degree yaw `theta`, the
constant-curvature integrated endpoint in the cycle start frame is
`x = s sin(theta)/theta`, `y = s (1-cos(theta))/theta`. Each final foot
target is the nominal foot rotated by theta and translated by this endpoint.
Yaw is distributed over four supported weight transfers and the final body
motion. The twelve joint trajectories use the original analytic IK, 13
stages, 40 mm planned foot lift, at least 25 mm planned support margin and
1.2 rad/s joint-velocity cap. Arc plans return to nominal relative joints,
not the original world pose. Slow/Normal/Fast use existing retiming.

Each completed arc requires all four lifts and placements, named floor
contacts, joint and body tracking, reconstructed foot support and a nominal
stance. Both ROS body-pose stream and native Gazebo pose independently verify
at least 25 mm in the requested translation direction and 3 degrees of
signed yaw; yaw error must be at most 4 degrees and XY endpoint error at most
25 mm relative to the plan. This rejects pure in-place rotation and pure
straight steps. Estimated foot placements are derived from observed poses and
joint states and are not independent foot-position measurements.

The offline test fixture gives minimum planned support margins of approximately
50.6–60.0 mm across the four directions. This is not live physical stability
evidence. The existing straight and pure-turn courses are unchanged.
A separate live CI procedure checks each arc, repeated arcs transitioning
to straight while a key remains held, stops, heading, translation and previous
teleoperation acceptance. Local Ubuntu/Gazebo acceptance remains necessary.

## Test

Use a fresh source directory:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch radscout_control teleop.launch.py
```

After enabling drive, start with normal speed. Hold Up+Left for two cycles,
release Left while continuing to hold Up, then release Up and verify standing.
Try the other three pairs from the robot's frame. Verify body heading and
world path in the panel. Confirm Space and relaunch work.

Simulation-only research checkpoint. Continuous exact velocity tracking,
sideways walking, and a faster/smoother dynamic gait are future work.
