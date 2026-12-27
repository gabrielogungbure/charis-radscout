# Changelog

## v0.13.0 — multi-waypoint industrial survey
- Ordered, allowlisted 0.125 m and 0.250 m survey stops with native endpoint corroboration, 5 simulated seconds of stationary dwell per waypoint, synthetic high-index classification, independent driver braking and automatic return home.
- New original amber/graphite industrial quadruped visual shell; baseline geometry, collisions, masses, joint and contact sensor definitions unchanged. Visual optics are illustrative, not operational sensors.
- Startup preflight reports stale same-user Gazebo processes; mission acceptance watches the launch and checker processes together and fails immediately on early launch exit. Mission dashboard handles normal SIGINT shutdown, with a bounded best-effort simulator pause on operator exit.
- Combined qualification includes obstacle refusal, pause and resume, two survey stations, home recovery, abort, lost supervision, and final stable standing; retains all v0.12 motion bounds.


## v0.12.0 — Supervised dynamic inspection mission

- Owner confirmed v0.11.1 manual Fast restart. Integrate its synchronized dynamic controller into the existing static inspection scene and supervised mission service interface, retaining all dynamic tracking/attitude/contact limits and the separate crawl and keyboard launches.
- Drive-side observed-corridor admission and predicted smooth braking before fixed inspection/home targets; measured arrival and four-foot standing required before dwell/return. Explicit stop/recovery and exclusive command/heartbeat ownership preserved. Scope remains static, straight, simulation-only; scans and relative survey index are synthetic.
- Combined live qualification covers blocked goal, pause/resume, inspection, five-second dwell, return, abort, lease loss and recovery; includes real read-only mission console and ten-second final standing.

## v0.11.1 — Dynamic feedback synchronisation

- Owner accepted all seven v0.11.0 automated motion sessions, but a manual fast restart exceeded the unchanged 0.20 rad guard (0.213 rad). Evidence shows recurring rear-left swing tracking lag; exact old joint timing was not recorded.
- Dynamic-only latest-sample joint subscriber and advancing pose/joint alignment within 25 ms, instead of allowing 150 ms of timestamp difference. Preserve all physical limits, gains, speed presets and gait geometry. Log the actual failed sample, joint identity, time skew and separate command/expected targets.
- Add short fast start, verified stop and sustained fast restart to the combined qualification. Previous fixed-gait and crawl/mission configurations remain unchanged.

## v0.11.0 — Interactive dynamic drive

- Preserve owner-accepted v0.10 forward trajectory and legacy crawl/mission. Generalize continuous oscillator for signed body-frame translation and rotation, with bounded speed presets, live feedback and rate limits.
- Add isolated command topic, explicit enable, sticky deadman and measured stopping/standing, keyboard/pointer input, speed slider and separate dynamic/crawl launch modes.
- Combined acceptance covers direction, curvature, speed changes, watchdog, stop and no-restart checks with independent native pose verification. Dynamic mission integration and live gait switching remain later tasks.

## v0.10.0 — Continuous dynamic gait qualification

- Add bounded continuous diagonal gait on the original position-controlled robot. Each stance leg moves continuously rearward under the body; swing legs advance in alternating diagonal pairs. Smooth ramp-up/down and bounded online roll/pitch/yaw and height feedback.
- Initial CI trials translated and remained upright but lacked simultaneous rear swing clearance. Separate gravity-frame swing compensation from stance PD and increase rear planned lift from 25 to 32 mm; retain measured paired clearance, contact and stability criteria.
- Second trial exceeded 0.20 rad tracking threshold with fast full-attitude compensation. Reduce to filtered vertical-only swing compensation, add an 18 mm forward COM bias, increase rear lift to 36 mm, and tune isolated simulated position gain to 0.18. Maintain original 0.20 rad tracking guard and measure error against preceding sent command as well.
- Repeat tests with the 60 ms lead and 0.18 servo gain exceeded the guard by 0.002–0.003 rad. Increase dynamic-only gain to 0.24, retaining the exact tracking and speed bounds.
- Dedicated isolated flat-floor trial with actual independently corroborated native travel, advancing pose/IMU/joint samples, named positive foot contacts, estimated paired lift clearance and 10 s standing recovery.
- Preserve validated v0.9.2 mission/crawl and all prior tests; dynamic trial is opt-in. This is a kinematic closed-loop gait, not torque-controlled MPC, real hardware or obstacle-qualified trotting.

## v0.9.2 — Faster continuous mission mobility

- Keep standard gait and mission selectable. Stream bounded compact cycles through the static corridor using an independent drive-side waypoint gate; hold for ten seconds only at waypoint, return, pause, abort, or watchdog stop.
- Retiming uses identical geometry, 0.55 s minimum stage and 1.13 rad/s design speed below the unchanged 1.2 rad/s ceiling. Preserve contact, joint tracking, native pose, support, and occupancy checks.
- Compare actual simulated motion and full mission time against the standard profile. No dynamic trot or hardware qualification.

## v0.9.1 — Mission console launch correction

- Owner accepted the complete v0.9 mission (9 verified cycles, 10 survey samples and 2.0 cm recovery home error) but reported the console did not launch.
- Capture the mission console selection before nested teleop disables its own panel, preserving the parent's interactive or read-only choice.
- Add separate actual X11 window visibility and supervision ownership smoke test and make the graphical acceptance require a visible console marker. No motion/profile changes; no need to repeat the owner-qualified mission to verify the launcher.

## v0.9.0 — Supervised inspection mission (owner accepted)

- Owner verified v0.8 on Ubuntu/Gazebo with all required acceptance stages passing and matching CI measurements.
- Add pure mission FSM, ROS services and supervision lease, operator dashboard, verified cycle-boundary pause/resume/abort and return, five simulated seconds of inspection dwell, native endpoint evidence and mission events.
- Default combined acceptance exercises blocked goal, inspection, pause/resume, return, explicit abort, heartbeat loss and explicit recovery in one world. Keep previous navigation regression under --full and independent gait guards unchanged. 194 offline tests; CI and owner mission acceptance passed.

## v0.8.0 — Navigation and inspection (owner accepted)
 
- Preserve the owner-qualified compact gait. Build static industrial obstacle collisions and matching ideal CPU planar range observations at verified endpoints.
- Publish LaserScan and OccupancyGrid, record occupancy PGM and evidence, reject an occupied or unknown straight corridor, gate each bounded motion cycle independently.
- Combined supervised clear and blocked waypoint acceptance, watchdog, verified retreat and synthetic survey. No native LiDAR, dynamic obstacle, detour or SLAM claim. 185 offline tests; CI and owner acceptance passed.

## v0.7.0 — Integrated inspection (owner accepted)

- Owner reported that the v0.6.1 GUI trial halted at the second diagonal landing despite all seven CI workflows passing. Retain that experimental profile and guard unchanged. Stop making experimental diagonal qualification a dependency for the inspection platform. Use the previously owner-tested compact teleoperation gait.
- Add supervised inspection launch, measured endpoint-linked deterministic synthetic field, map annotations, live last-sample/peak status and CSV evidence. No physical radiation-dose model, autonomous navigation, LiDAR or real hardware claim. No changes to motion geometry, control, recovery guard or safety limits.
- Add a single build-and-test command with an automated compact-gait out-and-back survey, motion watchdog, explicit stop, native displacement, position/frame/stamp and CSV/telemetry cross-checks. Optional full regression suite and separately reported wider-diagonal experiment. Archive evidence even on failure. Dedicated integrated CI plus existing teleop regression.

## v0.6.1 — Wider diagonal strides (experimental, owner GUI failed)

- Owner accepted final v0.6.0 GUI qualification with 68.5 mm native advance, 2.4 mm lateral drift, 30.90 active simulated seconds and 2.22 mm/s; 18.3% shorter duration and 23.1% speed gain versus the matched standard trial. All six CI workflows passed.
- Add distinct 25 mm diagonal stride (three cycles, planned 75 mm) with identical faster-profile phase timings, lift height, joint-rate, contact, IMU, support margin, native pose, foot lateral drift and standing gates. Reposition the projection seed for the second pair 10 mm rearward to reduce the wider plan's cycle-local peak excursion while keeping the COM on the planned support segment. Derive a wide-only radial cycle bound from the increase in sampled planned excursion (about 3.9 mm over the previous 50 mm), retaining the same residual allowance and a hard 55 mm cap; initial/final standing and all previous profiles keep 50 mm. Require at least 75 mm independently verified final body travel and 20 mm per paired placement, 22 mm per cycle body advance. Record measured speed, not an unmatched cross-environment speed gate. Dedicated three-trial CI and existing regressions.
- 175 offline tests; live qualification pending.

## v0.6.0 — Faster four-foot transfers (accepted)

- Owner's two faster GUI trials completed the diagonal motion and stable standing but missed the headless time threshold. Actual equivalent local standard trial: 37.82 s, 68.049 mm, 1.799 mm/s; faster trials 31.04/31.08 s, 68.251/68.100 mm, 2.199/2.191 mm/s. Both exceed the 15% time and speed improvement requirements on equivalent local evidence. Add explicit validated standard-run baseline option, retain fixed headless CI benchmark, and always preserve completed motion and timing evidence on a performance-only failure. No gait or motion safety change.

- Owner accepted final v0.5.9 cleanup commit: 68.0 mm native forward travel, 2.2 mm lateral drift, stable 10 s standing and clean shutdown; all five CI workflows passed.
- Add a separate faster diagonal profile and checker; shorten each four-foot align/centre phase from 2.00 s to 1.25 s while preserving accepted swing geometry and timing, all lift/placement/contact and body motion safety limits.
- The initial faster alignment and recentering candidate failed the unchanged 50 mm movement guard during the second landing. Restore 2.00 s pre-lift alignment and shorten only four-foot recentering after placement to 0.85 s; preserve every safety gate.
- Compare independently verified travel and active simulation duration to the fastest accepted v0.5.9 CI trial (34.88 s, 67.31 mm, 1.930 mm/s). Require at least 15% shorter duration and 15% greater measured mean speed.
- Display measured cycle count, duration and mean speed, and retain the last verified attitude indicators at completion rather than clearing them. Preserve standard repeated walk and all earlier checks. 170 offline tests pass; three new live trials and regression workflows pending.

## v0.5.9 — Repeated unsupported forward diagonal stepping (motion accepted; cleanup revision)

- Owner accepted v0.5.8; all four CI workflows passed.
- Repeat the qualified 20 mm cycle three times without resetting or restoring support. Retain all paired lift, placement, contact, IMU and nominal recovery checks.
- Verify native displacement and estimated advances of all four feet per cycle, cumulative forward travel and final ten-second stand. Log native cycle boundaries and durations.
- Expand the absolute trial arena only to 150 mm; keep cycle-local safety bounds. Add a separate checker, read-only panel status and dedicated CI.
- First candidate failed the 50 mm cycle-local translation guard during FR+RL lowering. Reduce repeated-only rise/lower timing to 0.55/0.50 s while retaining the 0.20 s measured hold, all clearance and contact checks, and 0.85 rad/s rate limit. Add timing regression test; 162 offline tests pass. The second candidate passed all five CI workflows but failed the same cycle-local motion guard on the owner's GUI run.
- Revise repeated-only planned lift from 25 to 20 mm, rise/lower to 0.50/0.40 s. Preserve 20 mm forward placement, 12–45 mm measured clearance, 0.20 s measured hold, joint-rate and all movement/contact limits. Record the rejected pose separately from the last verified pose; require three independent headless CI trials. All three 0.50 s-rise trials failed the same cached swing-contact gate, despite estimated 17–18 mm geometric clearance. Use 0.60 s rise to allow the existing contact evidence freshness window to expire; retain 20 mm lift, 0.40 s lower and all checks. 162 offline tests passed; all five live CI workflows (including three independent repeated runs) passed. Owner GUI trial passed with 68.5 mm forward, 2.1 mm lateral drift and 10 s stable standing.
- Owner saw a background ROS executor InvalidHandle after the locomotion PASS. Stop and join the worker before shutting down the executor, record cleanup.json and require clean process exit before printing final PASS. No gait changes. Add four offline lifecycle tests (166 total), capture stderr and require clean teardown in CI. Revised live verification pending. No continuous dynamic trot claim.

## v0.5.8 — Unsupported forward diagonal step (development)

- Owner accepted v0.5.7; all three previous CI workflows passed.
- Add a distinct single-cycle 20 mm forward diagonal trial, 25 mm planned lift, measured 0.20 s transient support and four-foot recovery after both pairs.
- Require both swing feet to independently advance and measure native model translation, four final foot advances and ten-second standing. Preserve stationary transient and earlier adaptive gait.
- 157 offline tests. New live acceptance pending; no continuous trot or sustained two-leg balance claim.

## v0.5.7 — Separate transient diagonal transfer qualification

- v0.5.6 still failed the 0.60 s sustained hold in live CI (10.4 mm clearance on rear-right). Retain that checker and failure as an unresolved target.
- Add a separate transient transfer checker: both diagonal pairs must demonstrate ≥0.20 simulated s of simultaneous measured clearance, ≥5 observations, ≤0.10 s sampling gap, original 12–45 mm clearance and all existing contact, tilt, COM and recovery limits. No claim of sustained balance, continuous trot or translation.
- Add dedicated CI and duration-specific regression tests. Live acceptance pending.

## v0.5.6 — Diagonal support timing correction (development)

- v0.5.5 failed owner and CI clearance gates (8.7 and 11.1 mm for the lower lifted foot); IMU trace shows growing angular velocity around the diagonal.
- Shorten each rise/lower to 0.65 s within the same 0.85 rad/s joint-rate bound, retaining the original 0.60 s measured hold and all clearance, contact, tilt and recovery criteria. This limits exposure, not a dynamic balance controller.
- Retain the first failing hold sample with measured geometry and contacts. Live requalification required.

## v0.5.5 — Unsupported diagonal support qualification (development)

- Owner confirmed v0.5.4 adaptive walking; both previous live CI workflows passed.
- Add separate supported-start diagonal lift experiment with small COM alignment, two opposite pairs, 25 mm planned lifts and four-foot recovery.
- Require actual support contacts, reconstructed simultaneous clearance, sampled IMU/COM bounds, native pose and ten-second standing holds. No translating trot or dynamic stability claim.
- Add offline regression tests, read-only support status and dedicated headless CI while preserving adaptive teleoperation. 153 offline tests passed; new live verification pending.

## v0.5.4 — Adaptive quasi-static walking (development)

- Accept owner-verified v0.5.3 unsupported posture recovery and both passing prior live CI workflows.
- Add opt-in adaptive teleoperation using the compact 80 mm forward stride and all eight commands. Change bounded IMU-based trim on four-foot weight shifts only, hold during swing/place, and return to nominal at cycle closure. Preserve Cartesian foot paths and validate sampled IK, support margins and rates before each command.
- Require fresh streamed support contact in adaptive mode; monitor sustained negative or stale required-foot evidence during actions, and check independent pose/IMU synchronisation.
- Add explicitly enabled, one-time commanded 2° roll bias during the first forward walking cycle, scored using measured recovery, not planned targets. No external force test.
- Integrate live IMU, body height, required contact and trim status into teleop; retain labelled final measurements on the stationary posture panel.
- 147 offline tests passed; independent live CI and owner verification pending. Crawl, compact and adaptive qualification run separately in CI.

## v0.5.3 — IMU posture feedback (development)

- Record owner acceptance of v0.5.2 compact walking (432 mm measured translation in five cycles) and supported diagonal rehearsal; both preceding live CI workflows passed.
- Add isolated, supported-start balance world with ideal 50 Hz IMU and four physical contact streams; preserve previous worlds.
- Use bounded body-frame posture IK and incremental measured-IMU correction, not an open-loop nominal reset.
- Qualify recovery from commanded roll and pitch biases, verify independent pose, named contacts, estimated foot drift and COM, and ten-second level hold.
- Add read-only monitor, explicit checker, per-run evidence, headless CI and regression tests.
- 140 offline tests passed; Gazebo runtime validation of the new experiment pending. No unsupported trot or hardware deployment claim.

## v0.5.2 — Compact gait and fixed-base trot rehearsal (development)

- Owner confirmed curved key combinations in v0.5.1.
- Compact weight-transfer targets and bounded adaptive retiming; retain the 13-stage contact-verified crawl, increase forward stride to 80 mm, preserve other command endpoints.
- Add selectable launch gait, default compact; accepted crawl remains available.
- Record planned and measured sway, cycle duration, native translation rate and sampled tilt without weakening contact or joint limits.
- Separate fixture-only two-cycle diagonal-pair trot rehearsal with measured FK simultaneous-lift checks; no unsupported trot.
- 133 offline tests pass; both gait modes and fixture rehearsal scheduled for live CI.

## v0.5.1 — Curved locomotion (development)

- Owner confirmed v0.5.0 arrow-key and relaunch acceptance.
- Add four compatible translation-plus-yaw chords: forward-left/right and reverse-left/right. Opposing keys still produce neutral.
- Plan 45 mm signed arc length and ±7° yaw per cycle, transforming all foot endpoints and distributing yaw across supported weight transfers.
- Verify signed displacement, heading, reconstructed foot placement, contact, joint/stance and independent native Gazebo measurements.
- Apply compatible same-speed chord additions/removals only at verified cycle boundaries; retain stop, timeout and neutral re-arm semantics for incompatible inputs.
- Preserve straight/in-place plans; original speed and geometry remain unchanged.
- 129 offline tests passed. Owner confirmed combined directional-key operation; historical CI status not rechecked here.

## v0.5.0 — Startup reliability (development)

- Owner-verified prior checkpoint: keyboard teleoperation with 0.194 m measured translation, three cycles and stable stop.
- Per-domain launch lock, session-conflict detection, hardware interface readiness before controller activation and bounded supervised Gazebo process-group shutdown.
- Regression coverage for duplicate launch, clean restart, missing/claimed interfaces and preservation of existing teleoperation behaviour.
- Package manifest uses valid version 0.5.0. Existing gait and geometry are unchanged. Owner confirmed operation and successful relaunch.
- Keyboard update: Up/Left/Down/Right are aliases for W/A/S/D, with independent held-key tracking, neutral on conflicting directions and unchanged Space stop, focus and speed interlocks. Arrow-key GUI acceptance pending.

## Unreleased — v0.4.9.1 verified arming

- Record v0.4.9 successful full CI and owner GUI startup failure after Enable drive.
- Replace transient native detach publishing with a persistent supported Jazzy ROS-to-Gazebo Empty bridge.
- Verify measured release, retry only from the supported pose, and require a continuous sampled nominal settling window, contacts and the existing stable hold before READY.
- Preserve startup samples and concise measured failure details; no gait/physics/stance limit relaxation.
- Correct invalid four-part package.xml version to 0.4.10; retain v0.4.9.1 checkpoint label. Add manifest version regression and ROS parser verification in CI.
- 116 offline tests pass; corrected live CI and local GUI acceptance pending.

## Unreleased — v0.4.9 interactive teleoperation

- Record v0.4.8.1 successful full CI and owner-local 51.8 cm wide/normal run.
- Introduce a separate open-arena teleop launch and companion WASD/hold-to-drive panel.
- Accept mutually exclusive bounded body-relative Twist translation or turn demand, quantized to existing validated speed presets.
- Add monotonic command lease, sticky cycle-boundary stop, verified ten-second hold and neutral re-arm.
- Cross-check actual relative body motion and signed yaw against native Gazebo poses at each cycle boundary; retain existing gait/foot-contact gates.
- 106 offline tests passed; dedicated live ROS/Gazebo trial and legacy regression passed. Owner GUI start rejected nominal stance; see v0.4.9.1.

## Unreleased — v0.4.8.1 rearward knee geometry

- Record owner-local successful directional manoeuvres and [full v0.4.8 CI](https://github.com/gabrielogungbure/charis-radscout/actions/runs/51621802435).
- Mirror sagittal hip/knee limits and nominal pose so all knees project towards the robot's rear; retain +X forward, hip mounts, feet and dimensions.
- Select the nonsingular analytical IK branch from the URDF knee limits and update fixed-base flexion test.
- Verify nominal knee centres, unchanged foot geometry, both IK branches, rejection of ambiguous limits, and unchanged directional gait/velocity gates.
- 95 offline tests passed; full CI and owner-local wide-stride GUI acceptance subsequently passed.

## Unreleased — v0.4.8 directional locomotion

- Record v0.4.7 successful Normal/Fast live comparison and owner-local slider acceptance.
- Add bounded reverse profile (60 mm stride, four cycles) and left/right turn profiles (signed 10 degree cycles, three cycles).
- Plan rotated foot targets and body yaw using analytic IK, COM support margins and existing joint-speed limits.
- Verify world-frame reverse translation and signed native Gazebo heading against streamed pose, along with foot placement, centre offset and a stable heading hold.
- Adapt course markings and operator telemetry to reverse travel or heading displays. Retain the speed slider.
- 93 offline tests passed; full directional CI and owner-local GUI directional trials subsequently passed.

## Unreleased — v0.4.7.1 speed slider

- Replace three speed radio buttons with a three-position slider snapping to Slow, Normal and Fast.
- Send preset selections on release and reflect server-selected speed; retain the READY/STOPPED interlock.
- Add offline slider mapping and interlock regression. No gait geometry, timing presets, controllers or acceptance bounds changed.
- Record owner-local v0.4.7 Fast result: 1.029 m travel, 11.1 mm absolute lateral drift, 12/12 cycles, 0.0047 m/s verified average; stable standing.

## Unreleased — v0.4.7 variable-speed locomotion

- Record v0.4.6 one-metre CI and owner-local acceptance.
- Add Slow, Normal and Fast trajectory presets and interlocked ROS speed services.
- Retiming preserves joint paths, body/foot endpoints and the hard 1.2 rad/s planned segment velocity limit.
- Add independently verified per-cycle and cumulative forward speed, active simulated time and active wall time.
- CI compares normal/fast one-metre trials, tests stopped-only speed switching and retains normal-stride regressions.
- 86 offline tests passed; live variable-speed acceptance pending.

## Unreleased — v0.4.6 one-metre walking

- Record v0.4.5 CI and owner-local wide-stride acceptance.
- Add 80 mm long-stride profile, 12 cycles and 1 m ground reference; retain 30 mm and 60 mm profiles.
- Require both pose stream and independent Gazebo world travel of at least 1.00 m on the long profile.
- Generalise CI and operator panel to profile-specific cycle budgets and course distances, keeping all stability and contact checks.
- Offline, CI and owner-local one-metre acceptance passed (1.0284 m native CI and 1.028 m displayed locally).

## Unreleased — v0.4.5 wide-stride walking

- Owner confirmed visible world translation and functioning Run/Stop/Resume on v0.4.4.
- Added bounded 60 mm stride profile and 50 cm visual course; retained 30 mm fallback.
- Preserved 13-stage weight transfer, 40 mm lift, 1.5x trajectory tempo, contact checks and stable cycle-boundary stopping.
- Added profile-specific native world and foot-advance acceptance, telemetry, and CI regression for both profiles.
- Offline, CI, and local wide-stride acceptance passed (51.6 cm owner-local, 51.58 cm native CI, stable standing).

## Unreleased — v0.4.4 operator-controlled walk

- Recorded owner-local three-cycle acceptance.
- Added bounded eight-cycle walking course, 1.5x tempo, fresh streamed contact checks, real ROS Run/Stop services and verified final hold.
- Added visual-only course markings, companion panel, measured distance and path topic.
- Corrected operator ROS argument parsing and expanded live CI to exercise the integrated walking launch. Recorded owner-reported walking distance, cycles and subsequent COMPLETE state.
- Added contact publisher readiness, supported-height release retry, verified native contact fallback only for a completely absent ROS stream, and retained local failure diagnostics.
- Added verified Stop/Resume, native Gazebo model pose comparisons at rest, visual survey posts, and integrated Stop/Resume/Stop CI acceptance.
- Clarified the physical front and body-centre course markers, added alternative GUI renderer and scene broadcast diagnostics, and bounded retries for transient native model lookup misses.

## Unreleased — v0.4.3 repeated unsupported walking

- Recorded CI and local headless/GUI acceptance of v0.4.2.
- Execute three consecutive verified quasi-static sequences without resetting or reattaching the robot, per-cycle and cumulative displacement checks, contact evidence and final stable hold.
- Added unique headless evidence folders and existing-world/lock checks.
- Velocity commands, dynamic balance and one-metre walking remain future work.

## Unreleased — v0.4.2 timestamp-order correction

- Handle bounded late pose/clock messages without changing the monotonic accepted timestamp or refreshing stale data.
- Cross-check the independent ROS simulation clock and publisher identity/count; reject true larger clock rollbacks and preserve diagnostic evidence.
- No changes to the gait or prior acceptance bounds.

## Unreleased — v0.4.2 pose monitoring correction

- The local single-step motion matched CI but the final stability test rejected a 5.952-second sampling gap.
- Added an opt-in Gazebo 3D body odometry publisher, persistent ROS 2 subscriber, source-timestamp pose/joint checks, and bounded hold recording.
- Retained all original motion and stability bounds; verify timestamp gaps, measurement freshness and frame identity.

## Unreleased — v0.4.2 unsupported single-cycle step

- Recorded owner-reported supported crawl acceptance.
- Added full-model COM projection, quasi-static support-triangle weight transfer, a bounded four-leg forward placement sequence and independent body-pose/contact evidence.
- Added offline and live unsupported stepping checks. Continuous walking remains a later gate.

## Unreleased — v0.4.1 supported crawl rehearsal

- Recorded owner-reported acceptance and CI evidence for three 60-second standing trials.
- Added URDF-derived analytical FK/IK, bounded two-cycle crawl trajectory planning, measured trajectory feedback and FK-estimated foot tracking reports.
- Added offline regressions and a fixed-base Gazebo rehearsal workflow. Free walking is not implemented by this checkpoint.

## Unreleased — v0.3 stationary standing repeatability

- Recorded owner acceptance of the ten-second unsupported standing trial.
- Added three fresh 60-second trials, initial/midpoint/final contact windows, pose sampling coverage and per-trial CPU/RAM/real-time diagnostics with CSV and JSON evidence.
- Introduced separate CI trials and aggregated repeatability verification.

## Unreleased — v0.3 supported-release standing trial

- Recorded owner acceptance of the fixed-base twelve-joint control experiment.
- Added an isolated detachable support, per-foot contact sensors and a bounded 10-second standing observation with pose/feedback checks and a failure pause request.
- Repeatability over three 60-second trials remains a later gate.

## Unreleased — v0.3 fixed-base control fixture

- Reused the accepted quadruped description; generate a controlled SDF with a permanent world-to-chassis anchor.
- Added simulated 12-joint position interfaces, joint state broadcaster, trajectory controller, clock bridge, bounded joint acceptance test and integration CI.
- No free-standing balance, gait or real hardware support.

## Unreleased — v0.2 paused Gazebo import

- Added a minimal gravity/contact world, paused spawn launch, Gazebo SDFormat import checks, model-presence and pause validation, and headless CI.
- Added an explicit Gazebo viewport and entity tree; local desktop visualisation confirmed by the owner. Fixed GUI verification to recognise successful colour-formatted log messages, with regression tests.
- Model remains unactuated; do not unpause until controller initialisation is reviewed.

## v0.1 — 12-DOF description baseline

- Replicated the leg macro at the four corners with mirrored lateral offsets and documented nominal joint positions.
- Added expanded-model verification of 18 links, 12 revolute joints, five fixed joints, kinematic symmetry and mass/inertia.
- Recorded the owner's first-leg and full-quadruped RViz visualisation evidence. The visual baseline is accepted; physics, full motion sweep and locomotion remain unverified.

## v0.1 first-leg checkpoint (historical)

- Added a reusable three-revolute-joint Xacro leg, initial front-left instance, fixed spherical foot, and joint slider visualisation.
- Recorded local chassis visualisation evidence; the first leg still requires local acceptance.

## v0.1 chassis checkpoint (historical)

- Added the first description-only ament_cmake package, original chassis Xacro, RViz display launch and source/expanded-URDF checks.
- Chassis visualisation must be verified locally; no legs, physics, controllers or sensors are implemented.

## Foundation restart

- Preserved the earlier prototype on the `archive/v0.1-prototype` branch.
- Established a staged charter, architecture, reference environment checklist, development roadmap and verification procedure.
- Retained the MIT licence and added minimal foundation checks.
- No buildable ROS 2 packages, running simulator or locomotion claims on this baseline.
