# v0.6.1 — Wider diagonal steps

The owner accepted v0.6.0 commit `e9e1b3f1c670b362323e44da392eee4233f70e43f727b71f7d4768d228146b41`: three cycles, 68.5 mm native travel, 2.4 mm drift, 30.90 simulated active seconds, 2.22 mm/s, 18.3% time reduction and 23.1% speed increase compared with the successful local standard profile, final 10 s standing hold and clean shutdown. All six CI workflow runs passed.

## Wide profile

The original 20 mm fast profile remains available as a regression. Increase step length to 25 mm (+25%): three cycles, planned 75 mm travel. Keep the 20 mm lift, 2.00 s align, 0.60 s rise, 0.20 s measured paired hold, 0.40 s lower, and 0.85 s four-foot recenter. A second-pair COM projection seed 10 mm rearward reduces the wide plan's peak cycle displacement while retaining COM alignment on the support segment. Every sampled IK point is validated; peak joint rate remains below 0.85 rad/s.

The previous measured GUI runs approached the standard 50 mm cycle-local translation limit on the second landing (up to 48.72 mm in the supplied action samples). The new wide plan deliberately moves farther: sampled planned peak 40.864 mm vs 36.964 mm. The wide-only cycle bound is precomputed as 50 mm plus this planned difference, approximately 53.900 mm (hard-capped at 55 mm), retaining the same 13.036 mm nominal residual allowance. No global radius increase, no change to stationary/standard/fast guards, and the final four-foot hold restores 50 mm. This geometry-specific adjustment is not an increased allowed deviation from the planned peak. The other existing contact, support drift, clearance, attitude, height, heading, joint tracking and lateral displacement gates remain compulsory.

Require each swing foot to advance 20–35 mm at each measured placement, each cycle's four feet to advance 20–35 mm and native body displacement at least 22 mm (existing 35 mm upper limit), cumulative native forward displacement at least the planned 75 mm, and final stable stand with four named contacts. All prior per-cycle native checks, pose/IMU timestamps and paired clearance holds apply. Record active simulation time, active wall time and measured native speed; compare local speed with the accepted local v0.6.0 run rather than mixing environments. This milestone qualifies wider motion; it is not a separate speed-improvement acceptance gate or a continuous dynamic trot. Three independent headless tests must pass.

## GUI test

Close previous launches, build the new source archive in a fresh workspace:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch radscout_control diagonal.launch.py
```

Terminal 2, same workspace, after standing controllers activate:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=radscout_standing
ros2 run radscout_control check_diagonal_wide.py
```

Expect `PASS: RadScout unsupported wider three-cycle diagonal walk.` only if every gate passes. Evidence path: `log/radscout-diagonal-wide/run-*/`. No baseline option is needed for this wider-motion test. On failure close and relaunch the simulator before trying again. Do not bypass a guard.
