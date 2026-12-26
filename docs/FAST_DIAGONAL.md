# v0.6.0 — Faster four-foot transfers

The owner accepted the final v0.5.9 cleanup commit `bcd1d220d5bb881c05c53ba521e937814192d338a7317c280495665f456e77ef`: 68.0 mm native body advance, 2.2 mm lateral drift, stable ten-second stand and clean monitor shutdown. All five CI workflows passed.

## What changes

Keep three 20 mm forward cycles and the same 20 mm lift, 0.60 s rise, 0.40 s lower, and 0.20 s measured paired hold. The first candidate shortened both alignment and recentering to 1.25 s, but encountered the 50 mm body-translation guard during the second landing. The revised profile restores qualified 2.00 s alignment and shortens only the four-foot recentering after placement to 0.85 simulated s. They still use the same Cartesian endpoints, smoothstep interpolation, analytical IK, checked intermediate support margins and joint rates. All prior lift, contact, IMU, placement, native pose, cycle-local and final standing bounds remain unchanged. Four-foot recovery and four-foot nominal stance remain mandatory; this is discrete position-controlled stepping, not a continuous dynamic trot.

## Baseline and acceptance

The three independent accepted headless v0.5.9 trials (GitHub Actions run [52001410500](https://github.com/gabrielogungbure/charis-radscout/actions/runs/52001410500)) had:

| Native forward travel (mm) | Active sim time (s) | Average forward speed (mm/s) |
|---:|---:|---:|
| 67.310 | 34.88 | 1.930 |
| 67.076 | 36.18 | 1.854 |
| 67.335 | 36.28 | 1.856 |

Active time sums the measured three cycle intervals including per-stage actions, contacts and native endpoint verification; initial/final ten-second standing and inter-cycle bookkeeping outside each interval are excluded. Speed is the sum of independently verified native cycle advances divided by this active simulation time. Wall time is logged separately, not used as a gait speed guarantee.

Use the fastest accepted run as the benchmark: active sim time must be at most 29.648 s (15% shorter than 34.88 s), measured average speed must be at least 2.219 mm/s (15% faster than 1.930 mm/s). The planned motion-plus-paired-hold time per cycle is 8.1 s vs 10.4 s (~22% shorter); actual measured timing may differ due to verification overhead. Three independent faster trials must pass and the existing standard trial remains available as a regression. Absolute speed is still deliberately low.

## Owner GUI test

Close all earlier launches; extract the exact new candidate commit into a fresh workspace.

Terminal 1:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch radscout_control diagonal.launch.py
```

Wait until standing controllers are active. Terminal 2 (same workspace):

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=radscout_standing
ros2 run radscout_control check_diagonal_fast.py
```

Expected final lines only if all checks pass:

```text
PASS: monitor worker joined before ROS executor shutdown.
PASS: RadScout unsupported faster three-cycle diagonal walk.
```

The read-only panel displays measured completed cycles, active simulated time and average speed; final indicators retain the last verified sample and clearly indicate ended telemetry. Evidence: `log/radscout-diagonal-fast/run-*/`. One motion checker at a time. On failure stop and relaunch a fresh simulation; do not manually bypass acceptance guards.
