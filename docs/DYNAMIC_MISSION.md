# v0.12.0 — supervised dynamic inspection

The owner verified the v0.11.1 manual fast start/stop/restart. This update combines the accepted dynamic gait with the v0.9.2 static inspection scene and mission console. No hardware, general path planning, SLAM, native LiDAR or real radiation measurement is claimed.

## Qualification

Close earlier RadScout sessions and run from a fresh extracted workspace:

```bash
bash scripts/run_acceptance.sh --dynamic-mission --gui
```

One build and automated scenario; the GUI is read-only and the test owns the mission supervision heartbeat. The test refuses an occupied goal, pauses a running segment, resumes inspection, checks five simulated seconds of stationary inspection, returns home, tests abort and loss of supervision, explicitly requests recovery, and verifies ten seconds of final standing. It compares measured active forward/reverse travel and elapsed simulation time (minimum 0.012 m/s combined active average). It does not infer actual speed from the speed preset.

## Operate

```bash
bash scripts/launch_drive.sh mission
```

Click **Start inspection**. **Pause** and **Abort / stop** initiate a bounded smooth deceleration, not an instantaneous emergency stop. Resume and Return home require explicit requests and verified standing. Test blocked goal exercises the same observed-map refusal. Closing the panel loses heartbeat and stops the mission without automatic restart. The original keyboard mode is `bash scripts/launch_drive.sh dynamic`; the original quasi-static supervised mission remains `ros2 launch radscout_control mission.launch.py` after sourcing the workspace. Never launch two control modes together.

## Design and limitations

- Original obstacles and ideal static CPU range model. Only the existing near-axis inspection waypoint (0.25 m) and measured home are qualified.
- Drive-side admission uses corroborated boundary scans, a conservative inflated footprint and ongoing stopping-corridor checks. Planned braking uses a smooth-ramp integral and empirical nominal speed; the measured native endpoint, not the prediction, determines success. A planned brake that measurably advances but undershoots by at most 10 cm may perform one corroborated same-direction correction per phase; the original tolerance is unchanged. An unexpected stop blocks the mission; no automatic retry. 
- Dynamic feedback synchronization, joint tracking, attitude, clearance, positive contacts and servo gain are unchanged. Each halt verifies two simulated seconds of four-foot standing per v0.11.1 and the acceptance ends with a ten-second stable hold.
- The mission console shows live robot position, measured speed and verified segment/survey count; map and survey update only after verified endpoints. The synthetic index is dimensionless, not a dose reading.
- Simulated static straight inspection only. Collision avoidance of moving or unknown obstacles, arbitrary waypoints, terrain, real sensors and hardware validation remain subsequent work.
