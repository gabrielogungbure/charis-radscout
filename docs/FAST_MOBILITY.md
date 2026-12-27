# Faster continuous mobility

This release keeps the validated compact crawl geometry and the original package architecture. It changes only fast timing for straight forward/reverse mission cycles and eliminates the otherwise mandatory ten-second standing hold **between consecutive cycles**. A hold is still mandatory after a waypoint, pause, abort, or watchdog stop. The drive process checks a fresh corroborated scan and its collision envelope before every cycle, and refuses further motion at the inspection waypoint or verified home tolerance. The continuous segment is capped at six cycles; the ordinary mission lifecycle and supervision lease remain intact.

## Run

From the extracted project root on Ubuntu 24.04 with ROS 2 Jazzy/Gazebo Harmonic installed:

```bash
bash scripts/run_acceptance.sh --gui
```

This builds, runs offline checks, then automates the inspection mission, including blocked goal, pause/resume, abort, heartbeat loss and recovery. The report includes active translation rate, mission translation rate, forward rate, and standing-hold count. Close the previous simulator before running. To launch the interactive mission console after acceptance:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch radscout_control mission.launch.py
```

To reproduce the original stop-each-cycle mission use `mobility:=standard` on the launch command, or `RADSCOUT_MOBILITY=standard bash scripts/run_acceptance.sh`. The optional `continuous-baseline` profile isolates the continuous scheduling change from faster trajectory timing; it retains original joint timing.

## Scope

Simulation-only, flat static scene; ideal range and synthetic survey, no hardware safety certification or dynamic gait. No changes to the original robot dimensions, joint limits, tracking tolerances, clearance, support margin, motion envelope or obstacle inflation. Native Gazebo endpoints supply actual travel; Gazebo simulation stamps supply timing. Faster stage timing is a candidate until live qualification succeeds. Future higher-speed dynamic locomotion requires a separate continuous two-leg balance/whole-body controller and validation, not simply increasing this crawl's speed slider.
