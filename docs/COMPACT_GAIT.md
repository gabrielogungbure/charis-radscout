# v0.5.2 — Compact gait and fixed-base diagonal-pair rehearsal

**Development candidate; simulation only.** The v0.5.1 owner-confirmed keyboard controls remain available.

## Launch the interactive test

Use a fresh terminal in the extracted repository root; close previous RadScout simulations first.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch radscout_control teleop.launch.py gait:=compact
```

Wait for SUPPORTED, select speed and click Enable drive. Wait for READY. Hold W or Up for several cycles, release to stop and wait for the verified standing hold. Repeat at Fast then try reverse, turning and combined keys (W+A, W+D, S+A, S+D or arrow equivalents). Stop and resume remain cycle-boundary operations, not emergency stops. The body pose is native Gazebo-verified at cycle boundaries. Speed means last complete cycle translation divided by elapsed simulator time, including stage verification overhead but excluding the separate stop holds; turning-only reports zero translation. The sampled sway is the maximum perpendicular distance to the planned chord in the cycle's start frame (for in-place turns, lateral offset). The panel shows simulator seconds, not wall-clock seconds.

For an apples-to-apples comparison, relaunch in a separate fresh simulation with:

```bash
ros2 launch radscout_control teleop.launch.py gait:=crawl
```

Compare identical Normal and Fast forward trials, using the last verified cycle speed, sampled sway, measured travel and stable stopping. Evidence: `log/radscout-teleop/run-*/plans.json`, `cycles.jsonl`, `events.jsonl`, `arming.jsonl` and any failure report. Never reuse a report directory.

## Design and acceptance

The compact planner moves each weight-transfer reference toward the interior of the three-foot support triangle only as much as its geometric margin requires, rather than always moving all the way to its centroid. It still checks actual mass-weighted planned COM margin at every lift/place sample (25 mm minimum) and keeps the existing measured margin, contacts, tracking, arena and nominal-return gates. Stage timing is retimed separately with a 700 ms planned minimum and a hard 1.2 rad/s sampled joint-speed limit. Forward stride is 80 mm instead of 60 mm; other motions retain their endpoints. Planned COM reserves are smaller than legacy crawl, so dynamic robustness must be established in simulation.

Offline fixture-model comparisons (not measured Gazebo performance):

| Forward mode | Nominal stride | Planned normal cycle | Planned fast cycle | Planned supported lateral sway |
|---|---:|---:|---:|---:|
| Legacy crawl | 60 mm | 18.0 s | about 12.7 s | about 75 mm |
| Compact crawl | 80 mm | 12.7 s | 10.0 s | about 50 mm |

Compare actual runtime in both modes; fail if any contact, tracking, native-motion or stable-hold gate fails. The CI matrix runs autonomous command sequences for both gaits, including timeout and all four arcs. The speed improvement above is a trajectory-planning prediction, not a measured speed claim. The compact gait can be disabled with `gait:=crawl`. Neither mode is suitable for deployment on real hardware.

## Diagonal-pair trot: isolated fixture only

The experiment uses alternating FL+RR and FR+RL swing pairs, 80 mm sweep, 40 mm lift, 5 s period, two cycles and smooth ramps. The fixture physically anchors the body. It is **not** a demonstration of dynamic balance or forward travel.

After closing teleoperation, launch the fixture:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch radscout_control fixture.launch.py
```

In a second terminal in the same workspace:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=radscout_fixture
ros2 run radscout_control check_crawl.py --gait trot
```

The checker requires the permanent anchor and verified controllers before commanding movement. It verifies individual joint tracking, two lifts per leg, simultaneous diagonal FK-estimated lifts, rejects mixed pairs and verifies nominal return and anchor. The expected final message is `PASS: RadScout supported trot rehearsal.` Full evidence is saved to `log/radscout-trot/`.

Next: measure freely walking compact-mode robustness and establish IMU/body-state feedback, contact-aware balance control and controlled dynamic-trot qualification before removing the trot fixture. The realistic robot model and later nuclear-inspired sensor/inspection stages remain separate milestones.
