# Development roadmap and acceptance gates

Each milestone starts only after its dependencies pass. The labels are planned versions, not tags or released software. The foundation is intentionally a documentation and CI baseline; no ROS runtime is assumed.

| Version | Work | Exit criteria | Initial status |
|---|---|---|---|
| Foundation | Agree scope, architecture, Git practices, environment checklist and CI | Archive verified; required docs and foundation tests pass | Accepted |
| v0.1 | Hardware baseline, Jazzy/Harmonic setup, first ament package, original model | Versions and graphics recorded; workspace builds; Xacro expands; links/joints and limits validated; RViz model inspected | Accepted — CI and visual baseline; full motion sweep not recorded |
| v0.2 | Minimal flat world, simulator launch and model spawn | First: verified paused import; then advancing simulation clock during explicit controlled tests, no fatal plugin/import errors; record CPU/RAM/real-time factor | Accepted — paused import, CI and local GUI; advanced clock and dynamics tested at v0.3 |
| v0.3 | ros2_control, joint states and bounded position control, posture | Active controllers and valid data; three 60-s simulated standing trials without a fall | Accepted — CI and owner-reported [three-trial repeatability](STANDING_REPEATABILITY_CHECKPOINT.md) |
| v0.4 | Analytic IK, gait trajectories, slow crawl/turn and stop logic | Three 1-m forward trials without falling; turn/reverse evaluated; command timeout and simulated stop verified | v0.4.1 and v0.4.2 accepted; v0.4.3 repeated walk accepted; [v0.4.4 operator walking](OPERATOR_WALK_CHECKPOINT.md) and [v0.4.5 wide strides](WIDE_STRIDE_CHECKPOINT.md) accepted; [v0.4.6 one-metre challenge](ONE_METRE_CHECKPOINT.md) accepted (one CI and one owner-local run); [v0.4.7 variable speed](VARIABLE_SPEED_CHECKPOINT.md) accepted and slider locally accepted; [v0.4.8 directional control](DIRECTIONAL_CONTROL_CHECKPOINT.md) accepted in CI and owner GUI; [v0.4.8.1 rearward knee geometry](REARWARD_KNEE_CHECKPOINT.md) accepted in CI and owner GUI; [v0.4.9 teleoperation](TELEOP_CHECKPOINT.md) passed headless CI; [v0.4.9.1 arming correction](TELEOP_ARMING_CHECKPOINT.md) owner GUI acceptance pending |
| v0.5 | Simulated IMU, LiDAR, optional RGB, odometry and TF | Required streams advance; frame tree coherent; malformed/stale data is handled; no dependency on camera for basic locomotion | Pending |
| v0.6 | Faster locomotion qualification, mapping and navigation, bounded speed and obstacle response | Repeatable mapping in mock world, goal reached within recorded tolerance, obstacle and lost-localisation cases tested | Pending |
| v0.7 | Synthetic survey field, sample messages and logs | Timestamped synthetic samples tied to position/frame; reproducible field and CSV output; no radiation-dose claims | Owner and CI accepted |
| v0.8 | Static obstacle range mapping and supervised straight waypoint navigation | Native displacement, observed map, blocked waypoint and cycle refusal, return | Owner and CI accepted; native LiDAR/SLAM and detours pending |
| v0.9 | Supervised mission FSM, dwell, return and abort | Integrated live mission with pause/resume, failure-injection and abort/recovery; three independent nominal missions remain a later repeatability target | Implementation, qualification pending |
| v1.0 | Model and sensor realism, constrained decision/research policy, reproducibility and release | Complete acceptance matrix, fresh-install reproduction, known limitations and verified tag | Pending |

Acceptance targets are initial research targets, not demonstrated capabilities or real-world safety requirements. Revise them only through a documented change with rationale and repeat the affected tests.

Use the [verification plan](VERIFICATION.md) to record evidence and [development environment checklist](DEVELOPMENT_ENVIRONMENT.md) before starting v0.1.

### Planned remaining locomotion and industrial-platform upgrades

- v0.4.6: 80 mm stride and one-metre walking accepted; further repeatability trials remain.
- v0.4.7: configurable speed presets and measured velocity within verified planned joint limits. Future continuous/dynamic gait requires separate controller validation.
- v0.4.8: bounded reverse walking and independently verified left/right heading changes, then continuous directional commands in v0.4.9.
- v0.4.8.1: rearward knee configuration accepted in full CI and owner-local wide-stride trial.
- v0.4.9: operator teleoperation and bounded ROS velocity commands with timeout and stop handling; headless CI passed. v0.4.9.1 corrects arming robustness for the owner GUI startup; offline verified, new live and local acceptance pending.
- After v0.4.9, before sensor integration: evaluate a standard Boston Dynamics Spot simulation model (official or appropriately licensed, ROS 2 Jazzy/Gazebo Harmonic compatible). If no suitable licensed model is available, develop an original Spot-class industrial quadruped design. Retain the validated RadScout model as a reference; independently revalidate geometry, mass, IK and controllers for the replacement model. This is a planned research milestone, not a claim of Spot hardware or software compatibility.

- v0.5.4: owner and live CI accepted adaptive quasi-static walking with bounded IMU feedback.
- v0.5.5: qualify unsupported stationary diagonal pairs before attempting a translating trot. Next milestones: repeat diagonal trials, transfer between support pairs, then measured forward translation with dynamic whole-body balance.

- v0.5.7: transient diagonal lifts passed owner and CI; sustained 0.60 s diagonal standing remains unqualified.
- v0.5.8: one forward diagonal cycle with both foot-pair placements and independently verified net translation (owner and CI accepted).
- v0.5.9: three consecutive forward diagonal cycles, independently verified cycle and cumulative translation, final standing, same 20 mm stride and transient hold (all five CI workflows and owner GUI accepted, including clean shutdown).
- v0.6.0: faster four-foot recovery, 0.85 s instead of 2 s, retaining the qualified 2 s pre-lift alignment and paired lifts/placements; compare measured active cycle time/speed to v0.5.9 (all six CI workflows and final owner GUI accepted).
- v0.6.1: 25 mm wide diagonal stride passed three headless trials, but owner GUI triggered the translation guard during the second landing. Experimental, not accepted for the main platform.
- Accelerated integration: use accepted compact/adaptive locomotion for the inspection platform, with independent experimental locomotion track. v0.7.0 combines operator drive, synthetic survey, sampled map, logs and one-command release checks. Next combined milestones: (1) LiDAR/obstacle world and supervised waypoint navigation, (2) mission FSM, dwell/return/abort and reporting, (3) constrained physical AI comparison and model upgrade with separate requalification. Dynamic gait remains research and must not delay inspection functionality. No skipped acceptance requirements: remaining capabilities are still pending until tested.

- v0.8.0: owner and CI accepted static obstacle ranging/mapping and straight supervised waypoint approach/return.
- v0.9.0: integrated operator mission console, dwell, pause/resume, operator abort and failed-supervision recovery. No real-world deployment or radiation measurement claim.
