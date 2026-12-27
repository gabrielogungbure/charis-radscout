# v0.9.0 — Supervised inspection mission

The owner confirmed the v0.8 qualification (3 ROS packages, 25.9 cm measured
outbound travel, forward range 0.780 to 0.521 m, independent obstacle admission
block, return within 6.4 cm, seven position-linked scans/survey readings).
This milestone uses that same static world, compact gait, native pose
verification, ideal CPU ranging and observed-map corridor guard.

## Automated qualification (one command)

From a fresh extracted v0.9 folder, with previous RadScout simulations closed:

```bash
bash scripts/run_acceptance.sh --gui
```

The required checks are offline tests, package build and a single combined
mission trial. Gazebo and a read-only mission dashboard open when requested.
Let the automated trial finish; do not start a second control client. It runs
the following scenarios in one simulator session:

1. Request an occupied inspection waypoint; refuse it without taking a step.
2. Start the clear inspection, pause during the first cycle and verify a
   stable hold, resume, reach the 25 cm target within 35 mm, hold at the
   target for at least five **simulated** seconds after standing verification,
   and return within 75 mm of the starting body-centre position.
3. Start another mission; explicitly abort during an active cycle. Verify the
   robot stands and does not restart. Request return, simulate supervision
   heartbeat loss, verify another controlled stop, reconnect and explicitly
   request return to finish.

The driver only sends service requests and supervision heartbeats, not joint
or velocity commands. The supervisor admits one bounded cycle at a time and
sends neutral as soon as it observes dispatch. Each cycle ends with the
existing ten-second stable standing gate. This intentionally conservative
mission is slower than the previous continuous walk. Do not interpret the
test as production-speed locomotion or precise docking.

## Interactive mission console

After a successful build, launch the real interactive console from the
project root:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch radscout_control mission.launch.py
```

No walking happens until **Start inspection** is clicked. Support release and
initial stable standing are automated. **Pause** finishes the active cycle
and holds; **Resume** explicitly continues. **Abort / stop** finishes only
the active cycle and requests a verified stand. **Return home** is available
after a pause, blocked decision or abort, when standing is corroborated.
**Test blocked goal** requests the known obstructed target. Closing the
console or losing its heartbeat triggers a cycle-boundary abort, not an
automatic restart. If a simulation failure prevents standing verification,
the mission reports failure rather than claiming a safe posture. Stop is not
an instantaneous hardware E-stop.

The console displays the observed occupancy map, verified robot position,
mission state, path, cycles, synthetic survey sample count and dwell timer.

## Architecture and evidence

- Pure mission FSM: explicit starts, fresh pose and survey, occupancy planning,
  one-cycle requests, dwell based on advancing simulator stamps, stop/hold,
  blocked decisions, pause/resume, return and supervision loss.
- ROS services: `/radscout/mission/{start,start_blocked,pause,resume,abort,return_home}`
  (Trigger), `/radscout/mission/heartbeat` (Empty), and
  `/radscout/mission/status` (JSON String). The mission supervisor is the only
  velocity-request publisher; the underlying drive gate remains independent.
- Evidence: mission event transitions, requested and verified cycles, dwell
  position/time/index, terminal status, acceptance summary, previous
  navigation PGM/JSONL, native cycle/standing evidence and survey CSV.
  The acceptance runner archives these in `log/radscout-acceptance/`.
  Interactive launches use a fresh `log/radscout-mission/run-*/` directory.
- `--full` separately adds previous navigation, inspection and gait
  regressions; wider diagonal remains an opt-in experimental profile.

This is supervised autonomy within a fixed straight corridor and an ideal
static CPU range model (not native LiDAR, SLAM or general obstacle avoidance).
The synthetic index is not radiation dose or a calibrated sensor. Arbitrary
waypoints, curved routes, dynamic obstacles, native sensor localisation,
more realistic model geometry, and higher-speed gaits require independent
qualification. The single combined live run and offline transitions are
an integration gate, not the original three independent repeatability runs.

## v0.9.1 console-only qualification

Owner mission acceptance passed, but the console was skipped because the nested
teleoperation launch disabled its own panel using the same launch configuration
name. v0.9.1 captures the outer selection before processing the nested launch.
The focused CI test launches a real Tk window under a virtual X11 display,
checks interactive supervision and a blocked target (zero walking cycles), and
checks the visible read-only console has no heartbeat publisher. The graphical
mission acceptance also now requires a visibility marker. No need to repeat the
previous mission for the launcher-only correction. To verify locally, build the
new version and open the interactive console using the command above.
