# v0.4.6 — One-metre walking challenge

## Prior acceptance

The v0.4.5 wide-stride checkpoint passed the complete [CI run](https://github.com/gabrielogungbure/charis-radscout/actions/runs/51493302057) and the owner-local GUI trial (24 Dec 2026, screenshot): 51.6 cm native Gazebo world travel, 8.4 mm absolute lateral drift, eight out of eight cycles, stable standing and Scene: match. CI measured 515.8 mm native travel and 7.7 mm absolute lateral drift.

## Configuration

| Profile | Nominal step length | Cycles | Nominal plan | Course reference | Accepted full-run travel |
|---|---:|---:|---:|---:|---:|
| short | 30 mm | 8 | 0.24 m | 0.25 m | 0.225–0.32 m |
| wide | 60 mm | 8 | 0.48 m | 0.50 m | 0.45–0.56 m |
| long | 80 mm | 12 | 0.96 m | 1.00 m | 1.00–1.13 m |

The one-metre challenge deliberately requires actual measured travel of
at least 1.00 m in both native Gazebo world pose and the streamed 3D pose
even though the analytical 12-cycle reference plan is 0.96 m. Prior
measured travel exceeded the nominal plan by about 7.5%; an approximately
1.03 m measured result is a hypothesis to verify, not a guaranteed outcome.
If a stable trial ends below 1.00 m, record it as unsuccessful for this
challenge and revise the plan transparently before rerunning. This is a
bounded cycle test, not a closed-loop metre-target distance controller.

The 13-stage sequence, 40 mm nominal lift, 1.5x trajectory timing and
existing 1.2 rad/s segment velocity cap remain unchanged. Offline fixture
calculations for 80 mm show a minimum planned COM support margin of
60.42 mm and maximum scaled joint speed of 1.0490 rad/s; nominal return
and all 48 planned placements pass the offline checks. Each cycle has
18 simulated seconds of planned joint movement; total planned movement
is 216 simulated seconds, plus verification, start/hold and simulation
overhead. Real elapsed time depends on the computer.

## Local GUI

Close old launches, extract a fresh workspace, and run from its root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch radscout_control walk.launch.py profile:=long gui_engine:=ogre
```

Wait for READY and click Run. Let all twelve cycles complete. Fixed amber
and teal lines indicate body-centre start and one-metre goal; the blue
face indicates +X front. The panel uses a one-metre plot, reports native
measured world travel and 12-cycle budget. Stop finishes a cycle and
verifies a 10 s simulated stable hold before Resume. It is not an emergency
stop. After COMPLETE restart for another fresh trial. Older profiles
remain available via `profile:=short` or `profile:=wide`.

## Recorded acceptance

On 24 December 2026, the owner supplied screenshots showing COMPLETE, 12/12
cycles, native world travel 102.8 cm, lateral drift -11.9 mm and Scene: match.
The body-centre marker crossed the fixed 1 m course line. CI measured
1028.4 mm native travel, 14.2 mm absolute lateral drift and a 10.00 s hold
with 198 observations and 0.060 s maximum pose gap. All workflow steps passed,
including Stop/Resume/Stop and both earlier profiles. The owner screenshot
does not provide unrounded local data; raw local logs were not supplied.

## Verification

- Compare native Gazebo and streamed 3D body positions at each cycle; each
  measured advance must be 60–105 mm, with final estimated foot advances
  at least 50 mm and intermediate placement advance at least 40 mm.
- Twelve consecutive cycles, four lifts and placements per cycle; support
  margins, foot contacts, joint tracking, pose freshness, height, and
  attitude guards unchanged except for the larger bounded course radius.
- Both native and streamed full-run forward travel: 1.00–1.13 m; cumulative
  lateral drift no more than 35 mm, independently checked. Stable
  ten-second final hold with four floor contacts.
- CI also tests Stop/Resume/Stop on the long profile and both earlier
  complete walking profiles. Preserve per-stage, cycle, hold, and native
  pose logs. Offline tests: 83 passed; [live v0.4.6 CI](https://github.com/gabrielogungbure/charis-radscout/actions/runs/51611647467) and owner-local validation passed.
- Repeat the accepted one-metre experiment three times before closing the
  broader locomotion milestone, then validate speed and turning separately.

No hardware deployment, nuclear safety claim, or dynamic walking capability
is implied.

```bash
bash scripts/check_operator_walk.sh full long
bash scripts/check_operator_walk.sh stop long
```
