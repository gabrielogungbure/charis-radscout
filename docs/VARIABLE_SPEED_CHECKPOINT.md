# v0.4.7 — Variable-speed quasi-static locomotion

## Scope

The previous [one-metre checkpoint](ONE_METRE_CHECKPOINT.md) passed in
[CI](https://github.com/gabrielogungbure/charis-radscout/actions/runs/51611647467)
and in the owner's local GUI. Increase speed by retiming the existing
13-stage sequence, not by changing stride length, contact logic, physics,
joint paths or the acceptance thresholds.

| Preset (80 mm gait) | Planned trajectory time/cycle | Planned time for 12 cycles | Peak planned joint segment speed |
|---|---:|---:|---:|
| Slow | 27.00 s | 324.00 s | 0.699 rad/s |
| Normal (v0.4.6 baseline) | 18.00 s | 216.00 s | 1.049 rad/s |
| Fast | 13.07 s | 156.81 s | 1.100 rad/s |

Fast uses variable per-stage tempo, capped at 2.2x the original unscaled
plan and targeted near 1.10 rad/s with headroom below the hard 1.2 rad/s
discrete planned segment limit. Normal reproduces the accepted 1.5x
timing; Slow uses the original 1.0x timing. The unchanged contact/pose/hold
verification adds overhead. Fast reduces planned trajectory time by
about 27%; the actual achieved velocity and wall-clock savings are
measured, not promised. The acceleration/contact transients of faster
physical motion require live simulation acceptance; no dynamic trot or
real hardware safety claims are made.

## Operator interface

Extract a fresh workspace, close past simulations and launch:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch radscout_control walk.launch.py profile:=long speed:=normal gui_engine:=ogre
```

The v0.4.7.1 panel displays a three-position speed slider (Slow, Normal, Fast), the
selected planned cycle duration, verified average forward speed in m/s,
and active simulated and wall time. The course reference, native Gazebo
position, live measured path and Run/Stop/Resume are retained. Select a
preset only while READY or after Stop has completed its 10 s stable hold
and shows STOPPED. Speed is locked during the cycle, STOP_PENDING, and
HOLDING. The slider snaps to the three validated planning presets and sends a speed
request on release (mouse or keyboard). Arbitrary intermediate speed values
and live mid-cycle retiming are not validated.

To compare speeds, first complete the one-metre course at Normal, then
restart in a fresh simulation at Fast. Set the initial preset using
`speed:=fast` if desired. Other stride profiles are unchanged:
`profile:=short`, `profile:=wide`, or `profile:=long`.

The reported speed is **cumulative independently verified native world
forward travel divided by summed active simulated cycle intervals**.
Intervals begin just before each cycle's first motion and end after
native world pose verification. They include in-cycle contact and pose
verification overhead but exclude start-up/release, between-cycle stable
holds, waiting for Resume, and the final hold. Wall time is separately
measured with a monotonic clock over those active intervals. Metrics update
at verified cycle boundaries; they are not instantaneous joint velocity or
body velocity. No estimate is displayed before the first valid cycle.

## Owner-local Fast trial

The owner reported a successful v0.4.7 GUI trial on the one-metre course:
102.9 cm native world travel, 11.1 mm absolute lateral drift, 12/12 cycles,
COMPLETE/stable standing, Scene: match, average 0.0047 m/s, 218.2 s active
simulation time and 239.5 s active wall time (panel display precision).
The slider-only patch does not change the accepted gait plans.

## Automated comparison and slider acceptance

[CI run 51616131814](https://github.com/gabrielogungbure/charis-radscout/actions/runs/51616131814)
passed all live verification steps. The normal one-metre walk achieved
0.00390 m/s over 263.76 active simulated seconds; Fast achieved 0.00489 m/s
over 210.62 simulated seconds, a 1.25x measured speed improvement. Fast
native world travel was 1029.9 mm, lateral drift 10.1 mm, and stable hold
10.02 simulated seconds. The owner subsequently confirmed the v0.4.7.1
slider worked locally. No new raw slider-specific local log was supplied.

## Verification

- All 87 offline tests pass: bounded retiming for all three stride profiles,
  unchanged joint positions/body and foot endpoints, locked speed selection,
  timing validation, and previous controls/pose/contact checks.
- All existing live stable pose, support margin, contact, joint tracking,
  native world displacement and 10 s hold bounds remain unchanged.
- Test selecting Slow before Run, rejecting a Fast service request while
  moving, Stop, selecting Fast once STOPPED and Resume, then Stop again.
- Full normal and fast one-metre tests independently require at least
  1 m measured travel and compare measured average forward speed and
  simulated active time. Run previous short and wide profiles at Normal
  for regression. The original v0.4.7 live CI and owner Fast trial passed; the slider-patch workflow was in progress when the v0.4.8 branch was prepared.

Useful headless commands:

```bash
bash scripts/check_operator_walk.sh stop long normal
bash scripts/check_operator_walk.sh full long normal
bash scripts/check_operator_walk.sh full long fast
```

Evidence includes initial normal `plan.json`, every retimed plan and its
metadata in `speed-plans.json`, selected speed and timing for each cycle,
and accumulated timing in `summary.json` or `failure.json`.

Next: after repeatable validation, bounded turn/reverse, teleoperation and
distance-target control. Getting much faster than quasi-static crawl
requires continuous gait and dynamic stability work, not simply raising
joint velocity limits.
