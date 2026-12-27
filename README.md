# Charis RadScout

[![Foundation checks](https://github.com/gabrielogungbure/charis-radscout/actions/workflows/foundation.yml/badge.svg?branch=main&event=push)](https://github.com/gabrielogungbure/charis-radscout/actions/workflows/foundation.yml)

**Simulation-first quadruped robotics for Physical AI research and remote inspection in nuclear-inspired industrial environments.**

Charis RadScout is an independent, open-source engineering research project. Its goal is to develop and validate an original quadruped robot in simulation, progressing from a basic robot model and joint control to stable locomotion, perception, inspection missions and constrained Physical AI.

## Development status

**v0.13.0 — multi-waypoint industrial survey qualification.** [Route and industrial concept](docs/INDUSTRIAL_SURVEY.md): two independently verified survey stations, static occupancy map and synthetic hotspot indication, automatic home return, combined fault tests, and a new original visual shell using the existing physical robot. Run `bash scripts/run_acceptance.sh --survey --gui`, then `bash scripts/launch_drive.sh survey`. Previous dynamic mission and keyboard modes remain available.

**v0.12.0 — supervised dynamic inspection mission.** [Dynamic mission qualification](docs/DYNAMIC_MISSION.md): use the faster continuous gait with the original static inspection map, independent braking and supervised pause/abort/return. Run `bash scripts/run_acceptance.sh --dynamic-mission --gui` then `bash scripts/launch_drive.sh mission`. v0.11.1 keyboard drive and v0.9.2 crawl mission are still available separately.

**v0.11.1 — interactive dynamic drive with synchronized feedback.** Owner v0.11.0 automated acceptance passed; a short manual fast start followed by a sustained restart tripped the tracking guard. The updated loop uses latest joint feedback and pairs pose/joint stamps within 25 ms; guard limits remain unchanged. [Drive qualification and controls](docs/DYNAMIC_DRIVE.md): forward/reverse, turning/curves, deadman, speed presets and distinct dynamic/crawl launch modes. Run `bash scripts/run_acceptance.sh --drive --gui`, then `bash scripts/launch_drive.sh dynamic`.

**v0.10.0 — experimental continuous dynamic gait.** Separate flat-floor simulation qualification: alternating diagonal support, smooth acceleration/deceleration and bounded online IMU posture feedback. Run `bash scripts/run_acceptance.sh --dynamic --gui`; standard mission remains unchanged. See [dynamic gait qualification](docs/DYNAMIC_GAIT.md).

**v0.9.2 — faster continuous mission mobility (qualification).** Continuous forward/return segments use an independent endpoint waypoint gate, less dwell overhead, and faster compact trajectory timing. Run `bash scripts/run_acceptance.sh --gui`; compare the original stop-every-cycle controller with `RADSCOUT_MOBILITY=standard bash scripts/run_acceptance.sh`. This is still a four-foot/three-foot quasi-static crawl, not a dynamic trot. See [mobility verification](docs/FAST_MOBILITY.md).

**v0.9.1 — mission console launch correction.** Preserve parent GUI selection before child teleop switches off its own panel; add real X11 window and supervision smoke checks without a walking trial. No changes to mission, gait or sensors.

**v0.9.0 accepted — supervised inspection mission.** [Mission integration](docs/MISSION_INTEGRATION.md) adds an operator mission console, explicit pause/resume/abort and return, waypoint rejection, measured inspection dwell, supervision lease and event evidence. `bash scripts/run_acceptance.sh --gui` exercises the combined mission automatically. The interactive console is launched via `ros2 launch radscout_control mission.launch.py` after building and sourcing. Owner and CI accepted all required stages (9 cycles, 10 samples, final recovery 2.0 cm); graphical launcher correction in v0.9.1.

**v0.8.0 accepted — navigation and inspection.** [Navigation integration](docs/NAVIGATION_INTEGRATION.md) adds solid static industrial obstacles, ideal CPU 2D ranging, observed occupancy map, straight waypoint supervision, and independent cycle admission refusal for blocked corridors. Run the combined acceptance with `bash scripts/run_acceptance.sh --gui`. No native LiDAR, dynamic obstacle or SLAM claim. Owner and CI verified 0.259 m outbound, 0.780 to 0.521 m forward range, obstacle refusal and 0.064 m home error; all required tests passed.

**v0.7.0 accepted — integrated inspection.** [Inspection and automated acceptance](docs/INSPECTION_INTEGRATION.md) brings the previously verified compact teleoperation gait, simulated body-pose telemetry and position-linked synthetic survey sampling together. One command builds, drives an automated out-and-back mission, checks stop/return and survey evidence, and archives diagnostics. Optional full and experimental runs remain separate. No model, controller or motion-bound change. Owner confirmed 178 tests, 3 packages, 0.259 m outbound, 5 survey samples, watchdog stop and return; all required acceptance stages passed.

**v0.6.1 experimental — wider diagonal strides (CI passed, local motion guard failed).** [Wider three-cycle trial](docs/WIDE_DIAGONAL.md) increases planned travel from 60 to 75 mm across three cycles while retaining the faster profile timing. The wide-only cycle displacement envelope is derived from the sampled planned excursion, preserving the previous deviation allowance; all other physical checks and v0.6.0 tests remain. All seven CI workflows passed, but owner GUI halted at the second paired landing. Keep this experiment opt-in; do not use it as a dependency for inspection.

**v0.6.0 accepted — faster diagonal transfers.** [Faster three-cycle trial](docs/FAST_DIAGONAL.md) initially tested 1.25 s alignment/recentering; live trials encountered the unchanged body-translation guard during the second landing. Revised profile restores the qualified 2.00 s alignment and shortens only four-foot recentering to 0.85 simulated s. Same 20 mm forward stride, 20 mm paired lift, 0.60/0.40 s rise/lower, 0.20 s measured hold, all position/IMU/contact limits. Require at least 15% improvement in measured cycle duration and average speed versus the fastest of three accepted v0.5.9 CI runs, or an explicitly selected, validated standard trial from equivalent local conditions. The owner’s two GUI trials established 17.8–17.9% shorter active time and 21.8–22.2% greater speed relative to the successful standard GUI trial. Final local qualification: 68.5 mm, 2.4 mm drift, 30.90 active simulated seconds, 2.22 mm/s, 18.3% shorter time and 23.1% greater speed than the accepted local standard trial; all six CI workflows passed. This remains discrete diagonal stepping, not a continuous trot.

**v0.5.9 — repeated forward diagonal stepping accepted.** [Three-cycle trial](docs/REPEATED_DIAGONAL.md) and cleanup revision passed all five CI workflows, including three independent headless trials. Owner GUI accepted final cleanup commit: 68.0 mm forward, 2.2 mm lateral drift, 10 s stable standing and clean executor shutdown.

**v0.5.8 — forward diagonal stepping.** Owner accepted the [single-cycle trial](docs/FORWARD_DIAGONAL.md); all four CI workflows passed. Measured native advance 22.85 mm, lateral drift 0.79 mm, and final stable standing verified.

**v0.5.7 development — transient diagonal transfer.** Sustained 0.60 s diagonal hold failed both v0.5.5 and v0.5.6. The new explicit transient-only qualification tests both 0.20 s transfers with original clearance, support and recovery bounds; sustained balance remains unresolved. Live verification pending.

**v0.5.6 development — diagonal support timing correction.** v0.5.5 failed actual diagonal clearance in both owner and CI tests. Shorten rise/lower without weakening hold, contact or clearance criteria; live requalification required.

**v0.5.5 development — unsupported diagonal support.** Owner confirmed v0.5.4 adaptive walking and both live workflows passed. The [diagonal support qualification](docs/DIAGONAL_SUPPORT.md) tests small unsupported alternating diagonal lifts, with estimated COM alignment and measured IMU/contact/clearance checks, followed by four-foot recovery. This is deliberately stationary, not a translating trot; the existing adaptive gait is unchanged. 153 offline tests pass; new live verification pending.

**v0.5.4 development — adaptive quasi-static locomotion.** The owner confirmed v0.5.3 unsupported posture recovery, and both v0.5.3 live CI workflows passed. The [adaptive walking checkpoint](docs/ADAPTIVE_WALKING.md) integrates IMU-driven attitude trim at four-foot gait boundaries, supervised support contact, measured recovery from an optional commanded posture bias, and live attitude/contact telemetry. The compact and crawl modes remain available. All 147 offline tests passed at that checkpoint; both live Gazebo CI workflows and the owner trial subsequently passed. No unsupported dynamic trot is claimed.

The [archived prototype](https://github.com/gabrielogungbure/charis-radscout/tree/archive/v0.1-prototype) retains the earlier implementation as a research reference. Its presence does not establish that its simulation works. Parts may be reintroduced only after review and acceptance.

## Technical platform

| Component | Target |
|---|---|
| Operating system | Ubuntu 24.04 LTS |
| Robotics middleware | ROS 2 Jazzy |
| Simulator | Gazebo Harmonic |
| Robot description | URDF / Xacro |
| Control | ros2_control and Gazebo integration |
| Languages | Python 3; C++ where justified |
| Build | colcon, ament, rosdep |
| Continuous integration | GitHub Actions |

The project starts with CPU/integrated-graphics-compatible experiments and verifies actual performance on the reference laptop before increasing complexity.

## Development roadmap

| Milestone | Deliverable |
|---|---|
| Foundation | Scope, architecture, repository and verification process |
| v0.1 | ROS 2 workspace and original quadruped description |
| v0.2 | Gazebo world and verified robot spawning |
| v0.3 | Controllers and repeatable standing stability |
| v0.4 | Analytical IK, supported rehearsal, stable walking and stopping |
| v0.5 | Locomotion reliability, improved gait and velocity control, then sensor integration and TF |
| v0.6 | Faster locomotion qualification, then mapping and navigation |
| v0.7 | Synthetic survey and inspection data |
| v0.8 | Supervised autonomous inspection mission |
| v0.9 | Constrained Physical AI experiments |
| v1.0 | Validated simulation release |

See the [detailed roadmap](docs/ROADMAP.md) for exit criteria and dependencies.

## Repository structure

```text
.github/workflows/   Continuous integration
docs/               Project charter, design, roadmap and verification
docs/decisions/     Architecture decision records
src/                Future ROS 2 packages
tests/              Foundation checks; runtime tests added by milestone
CONTRIBUTING.md      Engineering and contribution standards
LICENSE             MIT licence
```

## Getting started

1. Read the [project charter](docs/PROJECT_CHARTER.md).
2. Record your [development environment](docs/DEVELOPMENT_ENVIRONMENT.md).
3. Review the [proposed architecture](docs/ARCHITECTURE.md) and [verification plan](docs/VERIFICATION.md).
4. Run the foundation checks from the repository root with Python 3:

```bash
python3 -m unittest discover -s tests -v
```

The offline checks verify the project foundation and description source. The [quadruped checkpoint](docs/QUADRUPED_CHECKPOINT.md) describes the one-package ROS build and RViz validation. The [Gazebo spawn checkpoint](docs/GAZEBO_SPAWN_CHECKPOINT.md) documents the new paused import. The [control fixture checkpoint](docs/CONTROL_FIXTURE_CHECKPOINT.md) introduces bounded joint motion with a fixed chassis. The [standing repeatability checkpoint](docs/STANDING_REPEATABILITY_CHECKPOINT.md) is accepted; the [crawl rehearsal checkpoint](docs/CRAWL_REHEARSAL_CHECKPOINT.md) is accepted; the [unsupported single-cycle step](docs/INDEPENDENT_STEP_CHECKPOINT.md) is accepted; the [three-cycle walking checkpoint](docs/REPEATED_WALK_CHECKPOINT.md) and v0.4.4 operator control have been locally accepted. Continuous dynamic walking remains a later test.

## Safety and scope

This is a simulation-only research project, not a deployment-ready nuclear robot. Radiation survey values will be synthetic, not calibrated measurements. There is no physical robot interface, safety certification or claim of radiological suitability.

## Licence

[MIT License](LICENSE) — Copyright © 2026 Gabriel Ogungbure.

For contributions, see [CONTRIBUTING.md](CONTRIBUTING.md).
