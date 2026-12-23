# v0.3 checkpoint 3 — Repeatable stationary standing

The ten-second unsupported standing checkpoint passed both GitHub CI and the
owner's HP EliteBook local simulation. The fixed-base and ten-second
experiments remain available. This experiment changes no geometry, inertias,
controller gains or joint target pose.

## Acceptance protocol

Three **fresh** simulator instances are required. Each must activate both
controllers, attain the supported nominal pose, release the collision-free
support exactly once, settle for two simulated seconds, observe contacts,
then stand for at least 60 simulated seconds while monitoring state.

- At least 42 independent sampled body-pose observations per 60 s trial, with
  no simulation-time intersample gap exceeding 3 s.
- Chassis height 0.30–0.40 m; absolute roll, pitch and yaw <= 0.12 rad;
  horizontal displacement from origin <= 0.08 m; maximum measured joint
  position error <= 0.12 rad.
- Evidence of contact between each foot and the floor during initial,
  midpoint and final windows. These windows are not simultaneous calibrated
  force measurements or continuous verification of contact.
- Report observed real-time factor (joint-state simulation-time elapsed /
  monitoring wall time), host-visible CPU utilisation over the observation,
  and peak sampled host-visible used memory. These are indicative diagnostics,
  not Gazebo-only utilisation or acceptance limits.
- Any failed or missing trial rejects the batch. Each trial writes a raw CSV,
  JSON summary on success or failure information where available, plus launch
  and acceptance logs. The batch creates a combined CSV only after all pass.

## Run locally

Stop all previous Gazebo launches with Ctrl+C in their respective terminals,
extract a fresh workspace revision, and open a terminal in that workspace.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
bash scripts/check_standing_repeatability.sh
```

The batch is headless and automatically starts and shuts down each simulation.
At real-time factor near 1, the observation windows alone take three minutes.
Allow additional time for startup, settling, contact checks and cleanup.
The unique report directory is printed at start and end. The expected final
marker is `PASS: RadScout three independent 60-second standing trials.`
Do not start a separate simulation during the batch. Stop on failures; report
the terminal output and preserved trial logs. There are no new apt packages.
For a single graphical short test, continue to use the existing
[standing checkpoint](STANDING_CHECKPOINT.md).

The Actions workflow runs the three fresh trials on independent clean runners
and validates all three artifacts into a combined report. Local validation
uses the same single-trial script sequentially to check repeatability on the
reference laptop rather than across machines.

## Limitations

The robot holds an idealised closed-loop position-controlled stationary pose on
level ground. Sampling cannot exclude every between-sample transient; the
trial does not test disturbances, contact forces, actuator saturation, uneven
terrain, recovery or gait dynamics. No locomotion or physical deployment
readiness is claimed. These bounds are provisional research acceptance
criteria, not safety-rated limits. After local acceptance, begin analytic
inverse kinematics and supported slow-gait development in v0.4.

## Acceptance record

CI run [51449047612](https://github.com/gabrielogungbure/charis-radscout/actions/runs/51449047612)
passed all three independent 60-second trials and the aggregate check.
The owner subsequently reported that the local repeatability tests passed.
The local numeric logs were not supplied; acceptance is based on the owner's
report, not independently measured local metrics.
