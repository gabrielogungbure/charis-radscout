# v0.5.4 — Adaptive quasi-static walking

This is an opt-in feedback-integrated gait candidate built from the accepted v0.5.3 model and v0.5.2 compact walking. It uses a four-foot weight-transfer trim rather than dynamic diagonal support. The underlying 13-stage gait, leg order, Cartesian foot paths, pose/placement checks, 80 mm forward stride and native Gazebo motion verification are retained. Crawl and compact remain supported, and the default is still compact.

## Owner test: adaptive walking with a controlled posture bias

Close previous RadScout launches. In an extracted v0.5.4 workspace:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch radscout_control teleop.launch.py gait:=adaptive qualification:=true
```

Wait for SUPPORTED, select Normal speed, click Enable drive and wait for READY. Hold W (or Up) until the first full cycle completes, release and wait for STOPPED. The first forward cycle introduces a small, intentional commanded roll bias of +0.035 rad (about 2°), before subsequent four-foot shifts calculate bounded corrections from the measured IMU. This is not an external impact or push. The display retains the measured recovery percentage once the full cycle passes the independent motion checks. Other cycles run normal adaptive feedback, including reversing, turning and the combined W+A/W+D/S+A/S+D commands. No additional separate checker is needed. The terminal should show:

```text
PASS: measured walking posture recovery: ...% reduction.
PASS: cycle 1 forward; native advance=... mm; ...
STOPPED: stable standing verified; ...
```

For normal adaptive use **without intentional bias**, launch:

```bash
ros2 launch radscout_control teleop.launch.py gait:=adaptive
```

For regression/fallback launch the proven v0.5.2-style `gait:=compact` or `gait:=crawl`. A re-launch is required to switch gait modes. Keyboard stop still requests a verified cycle-boundary stop; simulation is paused on a failed guard. It is not an emergency stop suitable for hardware.

## Control and evidence

- The optional adaptive world adds the already verified v0.5.3 ideal 50 Hz IMU to the physical converted chassis, retaining original model mass and collision geometry. IMU and independent body pose both report about 50 Hz; the guard compares timestamps and orientation, and rejects invalid or stale data. The live panel is rendered from the status stream and labelled stale if it ends.
- At each four-foot shift, the new trim is `clip(previous_trim - clip(0.75*measured_roll_pitch, ±0.020), ±0.040)` radians with a 0.002 rad deadband. The trim is interpolated smoothly within the existing shift stage. No trim change during lift or place; the all-foot finish smoothly brings commanded trim to zero.
- The body-frame inverse transform adjusts planned joint positions while retaining the original world foot paths. Every sample checks reconstructed foot path, IK, mass-weighted support margin at least 25 mm, and peak joint speed no greater than 1.2 rad/s; slow the stage if necessary. These are planned checks, not force measurements. Offline corner tests across all eight commands yield at least about 35 mm planned support margin, not empirical robustness.
- Adaptive mode requires actual streaming named foot-floor contact evidence, unlike the optional native endpoint-only fallback in legacy mode. Required contacts are checked before every trim change and at every stage boundary. During an action, sustained negative required-foot evidence for more than 0.35 wall s since last positive evidence or no positive evidence for more than 1.2 wall s is rejected. The swinging foot is not a required support during lift/place. No contact is inferred from silence. Receipt windows are not safety-certified contact-force measurements.
- The qualification gate requires actual positive roll ≥0.022 rad, initial combined tilt ≤0.08 rad, subsequent measured combined tilt ≤0.018 rad and at least 45% reduction by the third shift. It also requires the complete existing movement and final standing checks. The optional bias demonstrates response to a deliberately commanded posture offset; external-force rejection, terrain adaptation, continuous torque balance and dynamic trot remain unimplemented.
- Per-cycle JSONL records source joint path checks, measured IMU timestamps, roll/pitch, trim, reconstructed support margin, contact evidence, actual native travel and speed, and qualification metrics. Reports are under `log/radscout-teleop/run-*/`. Failed runs record the last verified IMU and support status. The earlier stationary `balance.launch.py` monitor now retains last measured values explicitly labelled not live.

## Validation

All 147 offline tests pass. The seven added tests cover all eight compact-plan command types at trim corners, exact foot-path invariance, measurement-dependent correction, no switching trim during swing/place, rejection of false recovery, stale/negative contact supervision, and isolated IMU topology. CI runs the same full teleop sequence for crawl, compact and adaptive (with first forward-cycle bias enabled only for adaptive); the latter checks IMU evidence for all 13 stages, motion, speed, contact and re-arm results. The existing stationary IMU test is also rerun.

A successful live run is necessary before increasing speed. Adaptive supervision may add small cycle time overhead; no speed improvement is claimed. Next checkpoints: evaluate repeated trials and controlled external-force disturbances, implement continuous whole-body state estimation/control and qualify diagonal two-foot support in simulation. No unsupported dynamic trot or deployment in an actual nuclear facility is established by this checkpoint.
