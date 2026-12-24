# v0.4.8 — Bounded directional manoeuvres

## Goal

Extend the accepted forward crawl to reverse and in-place turning in a
flat Gazebo Harmonic world. The same position-controller, analytic IK,
foot sensors and cycle-boundary STOP/Resume gate are used. These are
separate fixed-budget trials, not arbitrary driving, navigation or
closed-loop pose control.

| Profile | Commanded motion | Cycles | Course reference |
|---|---|---:|---:|
| reverse | 60 mm toward rear (-world X) each cycle | 4 | 25 cm |
| left | nominal +10° yaw each cycle | 3 | +30° |
| right | nominal -10° yaw each cycle | 3 | -30° |

Robot front remains +body X (blue chassis face). With a fresh home pose,
left is positive yaw about +Z, right is negative yaw. For reverse the
teal line lies at world X=-0.25 m, and the arrow points toward it; the
robot does not turn before backing up. For turns, the amber ground ray
shows the initial +X heading and the teal ray shows the target heading.
Both originate at the body-centre reference; physical collision
geometry is unchanged. The turn panel plots a top-down body-centre
path and signed heading, plus verified angular velocity in degrees/s
rather than forward speed. Reverse reports positive distance along the
commanded -X course; native world positions remain signed in evidence.

## Analytic plan and safety gates

For straight travel the existing signed linear foot targets and stance
sequence are maintained. For a turn, each foot target is rotated by the
commanded angle around the initial body centre. Transfer weight to the
three supporting feet, lift and place the swing foot; with all feet
placed, rotate the body to nominal stance in the new heading. Each next
cycle uses the same relative joint plan, evaluated against that cycle's
observed starting yaw. No force, teleportation or set-pose commands move
the base. Offline repeatable kinematic fixtures show minimum planned
support margins of approximately 54.6 mm (reverse), 53.2 mm (left) and
61.2 mm (right), and Normal planned peak joint velocity below 1.05 rad/s.
These are offline estimates, not evidence that live contact dynamics
have passed.

For reverse, verify 40–85 mm rearward displacement per cycle and
215–300 mm full-course travel in both the streamed body pose and
independent Gazebo model world pose. Require no more than 35 mm lateral
drift. For each turn, require signed yaw in the commanded direction:
5–15° independently per cycle, and 24–40° on a full 3-cycle trial.
Every cycle also requires all four lifts/placements, positive estimated
foot movement along its rotated target direction, nominal endpoint,
45 mm maximum centre displacement per cycle and 65 mm cumulative
centre displacement. Native and streamed yaw must agree within 0.025 rad
(about 1.4°) at stationary query boundaries. During turns, roll/pitch
limits remain unchanged; the heading guard permits up to 0.85 rad in the
dedicated turn course and checks planned stage heading proximity.

At Stop or COMPLETE, verify the existing ten-second stable hold and
four positive foot contacts. A turn must hold the final observed heading
within 0.025 rad, not return to world yaw zero. Resume checks native
world position and heading have not changed. The previous forward
position/hold checks are unchanged. Stop remains a cycle-boundary
command, not an emergency stop.

## Local testing

Fresh workspace; close previous Gazebo launches and use separate
sessions for each profile.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch radscout_control walk.launch.py profile:=reverse speed:=normal gui_engine:=ogre
```

Wait for READY and Run. Let the four-cycle reverse trial finish.
Close the launch with Ctrl+C, then independently launch:

```bash
ros2 launch radscout_control walk.launch.py profile:=left speed:=normal gui_engine:=ogre
ros2 launch radscout_control walk.launch.py profile:=right speed:=normal gui_engine:=ogre
```

Run these one at a time, stopping the preceding launch. Use Normal for
first validation. Existing speed presets remain available but live
Fast directional acceptance has not been established. To drive the
robot with continuously selectable direction and velocity, first
complete these dedicated manoeuvre tests, then develop teleoperation.

## Acceptance and evidence

93 offline tests passed: forward regression, negative stride and
rotated foot IK, signed heading rejection, native/stream heading
agreement, heading-reference visual geometry, angular timing,
speed profiles and pre-existing safety checks. GitHub Actions will
run reverse, left and right at Normal with live physics and all prior
forward speed and stride regressions. Local GUI tests must verify the
body visibly reverses or changes orientation and that the final GUI
status is COMPLETE. The goal references are not precise pose-control
setpoints; measured travel and heading are recorded with tolerance.

```bash
bash scripts/check_operator_walk.sh full reverse normal
bash scripts/check_operator_walk.sh full left normal
bash scripts/check_operator_walk.sh full right normal
```

**Historical v0.4.8 acceptance (24 December 2026):** [full CI passed](https://github.com/gabrielogungbure/charis-radscout/actions/runs/51621802435); the owner confirmed all directions worked. The subsequent [rearward knee geometry](REARWARD_KNEE_CHECKPOINT.md) requires new live acceptance. The model is simulation-only; no
hardware or nuclear safety claims follow from these tests.
