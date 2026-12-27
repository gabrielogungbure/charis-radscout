# v0.8.0 — Supervised navigation and inspection

The owner-qualified v0.7.0 inspection gait is unchanged. RadScout now starts
in a small industrial-inspired static-obstacle world, with three solid Gazebo
equipment boxes. The one-command test combines a clear inspection waypoint,
rejection of a blocked waypoint, an independent motion-admission guard, a
command watchdog, a measured return, and the position-linked synthetic survey.

## Run the qualification

From the freshly extracted project directory, with previous RadScout processes
closed:

```bash
bash scripts/run_acceptance.sh --gui
```

Omit `--gui` for headless mode. The graphical run shows Gazebo and a read-only
occupancy dashboard. It executes automatically; do not send keyboard commands
or start a second publisher. The driver uses the same bounded drive interface
as teleoperation. `--full` adds the previous inspection and gait regression
suites; `--experimental` separately reports the unqualified wider diagonal
gait. The original standalone inspection launch is retained.

The new test tries a blocked goal at (0.95, 0) m, approaches the clear inspection
goal at (0.25, 0) m within 35 mm, and tests whether the next forward command
is refused by the drive guard. It then backs towards the starting body-centre
position, requiring a final error no greater than 75 mm and verified stable
standing. The first two forward cycles verify continuous motion and watchdog
stop. Return uses explicit cycle-boundary stops. These tolerances accommodate
the previously qualified bounded cycle lengths and are not precise navigation.

## Perception and motion scope

The sensor is an **idealised CPU analytic 360-degree planar range model** for
the three fixed obstacles, updated only at independently verified native
Gazebo standing/cycle endpoints. The same dimensions produce the Gazebo
collision and visual geometry. It does not use a native Gazebo rendering
sensor, dynamically inserted entities, reflections, radiation, or estimated
SLAM localisation. Its map is projected into the simulator world using
the measured pose. No pre-filled map is provided to the waypoint policy:
free and occupied cells arise from the ray observations. Unknown space is
treated as blocked by the corridor rule. Occupied observations persist
because the scenario is static. The motion layer refuses non-straight
commands in this particular test world and checks the next cycle's inflated
corridor against the latest verified scan map. Its 0.39 m research envelope
plus cell margin and 0.12 m longitudinal reserve are conservative design
assumptions for this flat-floor test, not a certified swept volume or real
robot safety guarantee. Gazebo motion and contact verification are unchanged.
The test drives near-axis waypoints only, not general curved routes or detours.

ROS outputs (endpoint timestamp, not a continuous scan):
- `/radscout/navigation/scan` — `sensor_msgs/LaserScan`, body-yaw planar frame
  `radscout_sim_body`; no-return represented by infinity.
- `/radscout/navigation/map` — `nav_msgs/OccupancyGrid`, 5 cm resolution,
  frame `radscout_sim_world`, unknown -1, free 0, occupied 100.
- Existing `/radscout/teleop/telemetry` includes scan/map snapshot and survey.

The map and survey share native world coordinates. The survey index remains
a synthetic dimensionless scalar, not a radiation measurement.

## Evidence and pass criteria

The acceptance runner saves a compressed archive under
`log/radscout-acceptance/` even on failure. The navigation subdirectory contains
`navigation_summary.json`, `navigation.jsonl`, `waypoints.json`,
`occupancy.pgm`, `survey.csv`, `cycles.jsonl`, `events.jsonl`,
`plans.json`, `launch.log` and `driver.log`. Offline tests verify ray/box
geometry, observed map, stale endpoint rejection, unknown and occupied-space
refusal, and gate behaviour. Live acceptance checks ROS scan and map agreement,
verified displacement and changing forward range, waypoint refusal,
actual cycle admission block, survey position correspondence, foot placements,
watchdog stop and verified standing after the return.

Next: native Gazebo range sensor/TF integration, route planning and obstacle
detours, supervised mission controls, then original or licensed more realistic
quadruped morphology with its own acceptance gates.
