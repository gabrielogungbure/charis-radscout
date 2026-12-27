# RadScout v0.13.0 — industrial survey proof of concept

## Run on ROS 2 Jazzy / Gazebo Harmonic

Close any previous RadScout simulation, extract a fresh project folder and run:

```bash
bash scripts/run_acceptance.sh --survey --gui
bash scripts/launch_drive.sh survey
```

The first command builds once and performs the combined automated scenario. The panel
is read-only during this test. The second opens the interactive mission console.
Select **Start survey**. Pause, resume, abort, and explicit home recovery retain
the previous mission semantics. A denied route cannot automatically restart.
Keep the earlier commands (`mission`, `dynamic`, `crawl`) for their respective modes.

## Scope and acceptance
- Two ordered body-centre waypoints: X=0.125 m, X=0.250 m, Y=0; then reverse to the independently verified start. The prior 35 mm arrival and 75 mm home tolerances are unchanged.
- A segment-specific target packet is allowlisted, lease-bound and acknowledged before motion. The target is latched on drive admission; a late packet cannot redirect moving legs. Every segment still checks the observed inflated corridor, native pose, live IMU, contact/joint/timing and controlled braking.
- Five simulated seconds of stable standing and a pose-linked survey sample at each station. Occupancy uses the existing ideal CPU 360-degree planar scan against static boxes; occupied evidence persists. Displayed high/low samples and positions correspond to logged data, not a fabricated interpolated heatmap.
- Synthetic relative index is dimensionless, with HIGH at 0.60. No radiation dose, physical radiation detector, sensor transport, SLAM, dynamic obstacle avoidance or arbitrary 2-D navigation is claimed. This is a first multi-waypoint straight-corridor experiment.
- The acceptance runner refuses an occupied target, verifies pause/resume, visits both waypoints, checks the high-index sample, returns home, exercises operator abort and supervision loss, and proves ten simulated seconds of final standing.
- Evidence: mission_summary.json, mission_events.jsonl, sessions.jsonl, navigation.jsonl, survey.csv and raw gait samples.

## Original industrial shell
The new amber/graphite visual package is an independent design inspired by industrial
inspection quadrupeds. It adds a segmented body fairing, bumpers, an upper payload rail,
vent panels, actuator caps, knee covers and a forward optical bar. There is no commercial
robot geometry, logo, model file or product-specific controller. The optical ports are
decorative representations of future sensors.

The survey launch uses this package; the previous single-waypoint mission and default
manual drive keep the baseline look. It modifies only SDF visual elements; offline tests
compare all nonvisual elements of the two generated worlds byte-for-byte. Physical
dimensions, inertias, joints, contacts and controller tuning are unchanged. Cosmetic
projections do not introduce collisions and do not represent a certified hardware envelope.

Next design stages: detailed parametric CAD-like link housings and payload mounting,
recomputed masses/inertia and collision meshes, calibration, then actual simulated
LiDAR/camera and radiation-response sensor plugins. New mechanics must be separately
qualified before replacing the validated baseline gait.
