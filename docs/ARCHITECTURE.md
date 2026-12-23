# Proposed system architecture

**Status: staged implementation.** Description and paused Gazebo import are accepted. The v0.3 development branch introduces a fixed-base control fixture; see the [checkpoint](CONTROL_FIXTURE_CHECKPOINT.md). Later package boundaries below remain proposed. The fixture uses a dedicated ROS domain and root controller-manager interfaces, rather than the future /radscout namespace.

## Logical architecture

```mermaid
flowchart TD
    O[Human operator] --> M[Mission and decision layer]
    M --> S[Simulation motion supervisor]
    S --> C[Locomotion and joint control]
    C --> G[Gazebo physics and robot model]
    G --> P[Sensor and state interfaces]
    P --> S
    P --> C
    P --> N[Mapping and navigation]
    N --> M
    P --> R[Synthetic survey and data logging]
    R --> M
    A[Future Physical AI] --> M
```

AI or mission outputs propose bounded goals; they do not directly command joint actuators. The simulation supervisor and controllers remain responsible for the allowed motion request. This is research-level software supervision, not a safety-rated function.

## Proposed ROS packages

| Package | Responsibility | Introduced |
|---|---|---|
| `radscout_description` | Original URDF/Xacro, link inertias and joint geometry | v0.1 |
| `radscout_bringup` | Reproducible launch and simulation parameters | v0.2 |
| `radscout_gazebo` | Self-contained SDF world and simulator resources | v0.2 |
| `radscout_control` | Controller interfaces, kinematics and locomotion | v0.3–v0.4 |
| `radscout_safety` | Simulated arbitration, timeouts and stop logic | v0.3–v0.4 |
| `radscout_perception` | Sensor interfaces and state/frame checks | v0.5 |
| `radscout_navigation` | Mapping, localisation and bounded navigation | v0.6 |
| `radscout_inspection` | Synthetic survey messages, sampling and logs | v0.7 |
| `radscout_mission` | Supervised waypoint and inspection state machine | v0.8 |
| `radscout_ai` | Constrained experimental high-level decision policies | v0.9 |

Package boundaries are intentionally prospective; splitting or merging requires a recorded decision and dependency review.

## Interface conventions

- Use standard ROS messages where suitable; document every custom message.
- Default robot namespace is `/radscout`; interface names are remappable.
- SI units; explicit timestamps; document simulation time and coordinate frame semantics.
- Proposed frame hierarchy: `map → odom → base_link → sensor/leg frames`. Introduce only frames supported by each milestone; do not fabricate localisation.
- Robot commands must be explicitly enabled, bounded and timed out. No hardware transport will be added to this simulation workspace.
- Synthetic survey index is dimensionless and never presented as measured dose.
- Separate deterministic algorithms from ROS node wrappers so unit tests run without the full simulator.

## Dependencies and trade-offs

Use the supported ROS/Gazebo pairing, vendor packages and standard ros2_control interfaces. Add dependencies only when the milestone needs them. The lightweight mock world comes before complex terrain, high-resolution sensors or learned policies. Record major decisions in [decisions](decisions/0001-simulation-platform.md).
