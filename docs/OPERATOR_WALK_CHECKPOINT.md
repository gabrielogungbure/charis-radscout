# v0.4.4 — Operator-controlled 25 cm walking experiment

The v0.4.3 three-cycle walk passed owner testing: 96.7 mm forward
displacement, 1.5 mm lateral drift, 0.0002 rad maximum sampled roll/pitch,
197 pose observations in 10.02 simulated seconds and 0.060 s maximum gap.
CI recorded 96.6 mm and 1.6 mm drift. This branch retains that accepted
revision and adds an opt-in simulated walking course.

## Run locally

Stop the previous Gazebo launch. Extract a fresh workspace and build:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

The small companion control panel uses Ubuntu's Python Tk package. Check
with `python3 -c 'import tkinter'`; if missing, install
`sudo apt install python3-tk` once. No new GPU is needed.

```bash
ros2 launch radscout_control walk.launch.py profile:=short
```

Gazebo and the RadScout Walking Control window open together. Wait for
READY, then click Run. The amber floor marks denote the start, teal marks
the 25 cm reference, white ticks 5 cm increments. No collision shapes or
forces are added by the course. The panel displays measured forward travel,
lateral drift, cycle count and a top-down actual pose path. ROS
`/radscout/walk/path` is nav_msgs/Path in frame radscout_sim_world; it can
also be displayed in RViz with that fixed frame.

Click **Stop at cycle end** during a walk to finish the current 13-stage
cycle, return to nominal stance and verify a ten-second hold. Stop is not
an emergency stop, instant pause, or real-world hardware safety mechanism.
One eight-cycle budget is allowed per fresh simulator. After a verified
STOPPED state, click Resume to continue the remaining cycles without
reattachment or reset. After COMPLETE, restart the launch to run again. Do not run check_step.py or another simulation concurrently.

For terminal-only control, start with `panel:=false`, then in a second
terminal source ROS and the workspace and set
`ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`. Call:

```bash
ros2 service call /radscout/walk/run std_srvs/srv/Trigger '{}'
ros2 service call /radscout/walk/stop std_srvs/srv/Trigger '{}'
```

Only call Stop during movement. It is handled at the next cycle boundary.

## Implementation and acceptance

- Eight successive 30 mm planned strides (240 mm nominal; near 250 mm
  expected from prior results). Same analytic IK, COM margins and motion
  order, with 1.5x tempo validated against 1.2 rad/s segment speed bound.
- Separate live ROS contact streams from four actual Gazebo foot sensors;
  require fresh named ground contact messages after each trajectory stage.
  These are receipt-time contact windows, not continuous force measurements.
- Maintain the earlier pose/clock checks and per-cycle lift, COM, joint,
  placement and displacement acceptance. Expand only the experimental
  world-radius guard to 0.42 m for the longer bounded course.
- Full completion: eight complete cycles, cumulative measured displacement
  225–320 mm, <=35 mm lateral drift, nominal stance and 10 s verified hold.
- Commanded stop: finish current cycle, no new cycle, preserve contact and
  final hold evidence. Headless CI sends the real ROS Run and Stop services.
- Reports preserve the plan, per-cycle and stage measurements, contact
  message counts, pose/clock diagnostics and sampled hold.

`bash scripts/check_operator_walk.sh full` runs headless full acceptance;
`bash scripts/check_operator_walk.sh stop` verifies Stop in a fresh world.
No real robot or dynamic feedback balance, /cmd_vel, turning, obstacle
avoidance or safety-rated stop is implemented. The faster mode remains
quasi-static with short measurement holds rather than dynamic uninterrupted
locomotion.


## Operator launch correction

The owner demonstrated 8/8 cycles with 25.8 cm measured advance and
-6.4 mm signed lateral drift using the graphical operator panel, after
starting the operator manually. The screenshot showed the final HOLDING
phase, not yet the completed stable-hold verdict. The automatic launch
had left the panel waiting. The operator now separates ROS arguments
from its application arguments and the launch reports operator exit
rather than leaving an apparently idle panel.

The live CI Run/Stop and full-walk tests now start the actual
`walk.launch.py` entry point with `gui:=false panel:=false`, rather
than manually starting the operator in a separate process. The GUI
itself still requires owner-side visual verification.


## GUI start/contact diagnostic correction

The owner confirmed the previous 8-cycle test reached COMPLETE, then
reported that the integrated launch reached READY but exited at initial
contact validation with all four contact samples absent. Absence of a
ROS contact message is not evidence of floor contact or of loss of
contact. The new startup sequence:

- Waits for the four ROS contact publisher endpoints before READY.
- Verifies descent to the existing nominal standing height after support
  release; one repeat release is allowed only at the original supported
  pose, before any gait command.
- Waits up to 12 wall seconds for fresh named ROS contacts. If and only
  if no contact messages at all were received, verifies all four feet
  directly from the Gazebo contact sensors, using the earlier standing
  and step acceptance method. A session using native contacts repeats
  the fresh parallel sensor queries at every stage and after final hold;
  no contact verification is skipped. Partial or negative ROS evidence
  fails rather than switching source. The native method does not claim
  ROS stream timing or receipt-window coverage.
- Records the settled pose, release attempts, and contact source in
  evidence. On a handled local test failure, the operator rejects further
  commands and retains the failure panel and requests a simulator pause
  if release was attempted. CI still exits on failure.

No change to planned stride, walking trajectory, or locomotion
acceptance limits. The precise cause of the original absent streams
requires the new diagnostic evidence on the owner's machine.


## Resume and independent native world displacement

The owner confirmed the contact correction and graphical Stop command.
The video showed the robot staying near the short reference ruler; the
camera changed orientation and the test ended early. Visual observation
alone did not establish the actual world displacement.

- Stop completes the current gait cycle and a 10 simulated-second hold.
  Resume is enabled only after the verified hold and continues the
  remaining eight-cycle budget from the measured stopped pose, without
  reattaching the support, resetting the cycle count or teleporting.
- At the settled start, every completed cycle, each verified hold and
  each resume, query the named RadScout model pose directly using
  `gz model -m radscout --pose`. Compare native world XYZ to the
  timestamped ROS odometry at rest within 10 mm, require 15–65 mm actual
  native world forward advance per cycle and 225–320 mm for all eight.
  An absent or inconsistent native measurement fails the experiment.
- Display last verified native world travel separately in the panel.
  The two visual-only upright survey posts indicate X=0 and X=0.25 m;
  they have no collisions and cannot alter locomotion.
- Save each hold as a separate checkpoint and retain all native pose
  checks in the cumulative evidence. CI explicitly exercises Run,
  Stop, Resume and a second Stop, plus the full eight-cycle experiment.

This is still the bounded quasi-static 25 cm experiment, not a dynamic
walking controller or a one-metre acceptance trial. The native query
validates simulator model coordinates; it does not validate GUI renderer
synchronisation by itself.


## Visual/world discrepancy investigation

The owner's next recording showed 3 cycles and 9.7 cm native world travel,
4 cycles and 12.9 cm, then 5 cycles and 16.1 cm; the visual displacement
was not convincing. The stop hold failed with a native CLI response
"No model named <radscout> was found" from the correct world, despite
successful native queries at previous cycle endpoints. Headless CI
independently verified 258.0 mm across eight cycles and Stop/Resume/Stop.

- The new blue front face is on the URDF +X/front side. A white roof
  stripe marks the body centre. The ground arrow points +X (screen-right
  in the initial side view), amber marks centre X=0, teal marks centre
  X=0.25 m. These are visual-only, not collision geometry or propulsion.
- Try the default renderer first; `ros2 launch radscout_control walk.launch.py gui_engine:=ogre`
  enables the alternative Ogre renderer if installed. It changes the
  GUI engine only, not Gazebo physics. Do not claim it cures the discrepancy
  until confirmed visually. A headless server may also be viewed separately
  with `gz sim -g` in the same GZ_PARTITION for diagnosis.
- Native CLI queries retry up to three times on empty/timeouts or the exact
  "no model" response in the intended world. Wrong-world, malformed, or
  inconsistent real poses still fail. No missing sample is accepted.
- At each native pose checkpoint also try querying the SceneBroadcaster
  dynamic pose topic. Record match/mismatch/unavailable independently
  of the physics verdict. This does not prove the GUI actually rendered
  the pose. The panel retains the last recorded path on a paused failure.

The native physics pose, odometry and scene broadcast must be distinguished
from what the 3D renderer displays. No root renderer defect is yet confirmed.
The stride and eight-cycle budget remain unchanged.
