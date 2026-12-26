# v0.7.0 — Integrated inspection

The owner asked to reduce the cycle of repeated small releases/manual test commands. The v0.6.1 experimental wider diagonal gait passed all seven CI workflows but triggered a body-translation guard on owner GUI. This is a genuine motion failure; it remains experimental and unchanged. The main inspection platform uses the already qualified compact teleoperation gait rather than waiting for a dynamic trot. No URDF, physics model, motion trajectory, controller or guard changes.

## Combined capability

- Launch the existing Gazebo robot and keyboard/pointer controls in supervised inspection mode.
- Record one synthetic field sample at initial verified four-foot standing, and at each independently verified completed gait-cycle endpoint. Each record requires an advancing simulator stamp, a native body endpoint corroborated by fresh odometry, and the expected cycle count.
- Deterministic dimensionless field in the world XY plane with a known research-test source at (0.35, 0.00) m. It is **not** a radiation-transport calculation, physical detector, dose rate, radiation safety limit or nuclear deployment qualification.
- Survey sample markers on the world path, latest and peak relative indices, sample count, and CSV with native and corroborating pose coordinates, frame and timestamp. Survey mode does not command motion.
- Future: actual LiDAR and obstacle world, waypoint navigation, supervised mission state machine, realistic licensed/original model and constrained AI. These are **not** implemented in this release.

## Automated local acceptance

Close previous RadScout/Gazebo launches. In a freshly extracted workspace run:

```bash
bash scripts/run_acceptance.sh --gui
```

This runs the offline source tests, builds the workspace once, launches Gazebo with the controller panel disabled to avoid competing command publishers, and automatically drives three forward cycles and one reverse cycle with timeout and explicit stop tests. It verifies native body advances, four lift/placement events per cycle, three ten-second stable stop holds, five position-linked survey records, increasing index approaching the test field and decreasing index on return, and the CSV against dashboard telemetry. It closes the dedicated simulation and creates one archive under `log/radscout-acceptance/run-*.tar.gz`. No manual keyboard input or second terminal is needed. Use the default without `--gui` for lightweight headless testing. Archive includes actual logs and report.json even on failure. If it fails, provide this single archive; do not repeat tests individually.

`--full` additionally runs compact and adaptive full-direction teleoperation, stationary IMU recovery and repeated standard diagonal checks in fresh isolated worlds; no rebuild. `--experimental` also runs the wider diagonal profile, classified separately: a failure is recorded as an experimental failure and does not change the required inspection verdict. Do not interpret a required-suite pass as qualified wider diagonal motion.

## Manual GUI preview after automated acceptance

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch radscout_control inspection.launch.py
```

Use Enable drive, WASD/arrow keys or mouse, speed slider and Space/Stop. Drive toward positive X and observe sampled relative survey index. The map represents measured world pose and sampled synthetic field values only, not SLAM or navigation. CSV evidence is saved in the shown teleoperation run directory. Release/stop retains the original bounded cycle semantics.

## Faster project delivery

One owner acceptance at the end of each larger integrated milestone, not after every code change. Keep experimental locomotion optional, test changes in headless CI before handoff, run equivalent GUI tests automatically on the owner's machine, retain failed evidence in a single archive, and separate experimental status from release-required status. Next bundles: perception and waypoint navigation; supervised inspection mission/reporting; realistic chassis and Physical AI evaluation. Retain known-good motion fallback and all active safety checks.
