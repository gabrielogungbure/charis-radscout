# Charis RadScout

[![Foundation checks](https://github.com/gabrielogungbure/charis-radscout/actions/workflows/foundation.yml/badge.svg?branch=main&event=push)](https://github.com/gabrielogungbure/charis-radscout/actions/workflows/foundation.yml)

**Simulation-first quadruped robotics for Physical AI research and remote inspection in nuclear-inspired industrial environments.**

Charis RadScout is an independent, open-source engineering research project. Its goal is to develop and validate an original quadruped robot in simulation, progressing from a basic robot model and joint control to stable locomotion, perception, inspection missions and constrained Physical AI.

## Development status

**v0.4.9.1 development — verified teleop arming.** The v0.4.9 dedicated live headless [teleoperation CI](https://github.com/gabrielogungbure/charis-radscout/actions/runs/51665946754) and [directional regression CI](https://github.com/gabrielogungbure/charis-radscout/actions/runs/51665946616) passed. The owner reported an unsupported-start rejection in the Gazebo GUI after Enable drive. The [arming correction](docs/TELEOP_ARMING_CHECKPOINT.md) keeps a persistent release bridge, verifies actual downward movement and a continuous nominal settling interval, and records measured startup evidence. The ROS manifest packaging error in the first archive is corrected (control package 0.4.10). All 116 offline tests pass; corrected live and owner GUI acceptance are pending. Existing gait and controller bounds are unchanged.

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
| v0.5 | Sensor integration and TF |
| v0.6 | Mapping and navigation |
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
