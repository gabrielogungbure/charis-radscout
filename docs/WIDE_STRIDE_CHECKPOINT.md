# v0.4.5 — Wider quasi-static strides

## Objective

The owner confirmed v0.4.4 visible forward movement and working Run, Stop and Resume.
This development branch increases distance per step without accelerating the
existing weight-transfer sequence or introducing a dynamic gait. It is simulation-only.

| Profile | Nominal stride | Planned distance (8 cycles) | Visual goal | Full-run travel acceptance |
|---|---:|---:|---:|---:|
| short | 30 mm | 240 mm | 250 mm | 225–320 mm |
| wide | 60 mm | 480 mm | 500 mm | 450–560 mm |

The course goal is a fixed world reference, not a precise distance controller.
The planned joint trajectory duration remains 18 simulated seconds per cycle
(13 stages at the previously accepted 1.5x tempo). Actual run time depends on
contact verification, simulator real-time factor, native pose queries, and
the ten-second stationary hold. The nominal stride distance doubles; an exact
halving of elapsed wall time is not promised.

## Local run on Ubuntu 24.04 / ROS 2 Jazzy / Gazebo Harmonic

Close all previous launches; extract a **fresh** workspace and use new terminals.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch radscout_control walk.launch.py profile:=wide gui_engine:=ogre
```

For the original short profile use `profile:=short`. The GUI renderer can
also be set to `gui_engine:=ogre2` where appropriate. Wait for READY, then Run.
Amber is the fixed body-centre start, teal the goal 50 cm forward along +X,
and the blue face identifies the physical front. The panel plot scales with
the selected course. Stop completes the current cycle and verifies ten
simulated seconds of standing before Resume is enabled. Resume does not reset
position, reattach support or restart the eight-cycle budget. After COMPLETE
restart the launch for another trial.

## Acceptance

- 13 stages per cycle; four lifts and placements; unchanged 40 mm planned
  clearance, joint limits, velocity cap of 1.2 rad/s and COM support margin.
- Both streamed position and independent native Gazebo model pose must progress;
  wide native/streamed per-cycle advance 45–85 mm and each final estimated foot
  advance at least 35 mm; each placement advance at least 25 mm.
- All existing named contact checks, positivity/freshness policy, pose stream
  guards, lateral drift limit (35 mm), stationary native pose cross-check and
  ten-second stable hold remain in force.
- Full wide run: eight cycles, independent native and streamed forward travel
  450–560 mm, all four contacts, hold and COMPLETE.
- Stop/resume/stop regression requires additional world translation without
  resetting or releasing support again.
- Short-profile acceptance remains unchanged. Evidence records chosen profile,
  per-cycle and cumulative displacement, native world poses and hold samples.
  See `log/radscout-operator/` for the local report.

## Verification status

At the v0.4.5 checkpoint, 79 offline regression tests passed, including 60 mm inverse-kinematics planning,
nominal joint return, scaled trajectory validation, world displacement rejection,
and visual course geometry. The offline model's minimum planned support margin
for the 60 mm cycle is approximately 60 mm. The subsequent live acceptance passed in [GitHub Actions run 51493302057](https://github.com/gabrielogungbure/charis-radscout/actions/runs/51493302057).

| Evidence | Native forward travel | Lateral drift | Cycles | Hold |
|---|---:|---:|---:|---|
| Headless CI | 515.8 mm | 7.7 mm | 8/8 | 10.02 s |
| Owner-local GUI, 24 Dec 2026 | 516 mm (display precision) | 8.4 mm | 8/8 | COMPLETE, stable standing verified |

The owner screenshot indicated Scene: match and matching world travel; no raw local log was supplied. The headless Stop/Resume/Stop regression and 25 cm profile regression also passed. No larger step, dynamic trot, real hardware
or autonomous navigation is enabled.

```bash
bash scripts/check_operator_walk.sh stop wide
bash scripts/check_operator_walk.sh full wide
bash scripts/check_operator_walk.sh full short
```

Future milestones: tune longer strides (80–100 mm only after fresh kinematic
and physical checks), longer course, gait timing and speed, then turning and
bounded velocity commands. Retain repeatable evidence before advancing.
