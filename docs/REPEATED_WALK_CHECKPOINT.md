# v0.4.3 — Three-cycle unsupported forward walking

Dependency: v0.4.2, commit
`431b892be5b49d83cfaf081a0741b02c20bf1f9c39a7acc0494083b66df16dda`,
passed the [CI run 51463629332](https://github.com/gabrielogungbure/charis-radscout/actions/runs/51463629332).
The owner ran the headless test locally: 32.2 mm advance, 0.5 mm lateral
drift, 0.0002 rad maximum sampled roll/pitch, nominal return error 0.0000
rad, 197 pose observations over 10.00 s, maximum gap 0.060 s and zero
reported late/duplicate pose or clock packets. The owner then reported
successful GUI testing. The earlier accepted revision and standalone
single-cycle command remain available.

## Experiment

Release the support only once. Repeat the previously validated 13-stage
quasi-static gait for three consecutive cycles, each nominally advancing
30 mm. Execute all 39 stages without a simulation reset, reattachment,
teleport, or independent restarting of the robot. Planned cumulative
forward travel is 90 mm; the final ten-second stationary hold begins only
after completing the third cycle. The planner retains the same joint
trajectory, COM targets, 40 mm foot lift, contact checks and geometry as
v0.4.2. The observed starting body/foot positions of each cycle define the
reference for evaluating that cycle's displacement; they do not provide
feedback corrections to the gait.

## GUI acceptance

From a freshly extracted revision, with no previous Gazebo simulations open:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch radscout_control standing.launch.py gui:=true pose_stream:=true
```

Wait until both controllers are active. In a second terminal in the
same workspace:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=radscout_standing
ros2 run radscout_control check_step.py --cycles 3
```

The robot should complete three forward cycles and stand. Each cycle
consists of deliberate weight shifts, sequential lifts/placements and
the final centre transfer. It includes measurement holds between stages,
so this is repeated quasi-static locomotion rather than uninterrupted
dynamic walking. The test takes several minutes.

For automatic headless acceptance instead, stop any GUI launch and use
`bash scripts/check_step.sh 3` after building. It creates a fresh evidence
directory, detects an existing standing world where discoverable, and
locks out another automated run. The default `--cycles 1` keeps the
single-cycle acceptance marker intact.

## Acceptance checks

- Three complete ordered cycles, 13 successful stages, four lifts and
  four placements in each cycle; no resets between cycles.
- All previous v0.4.2 joint error, body attitude/height, three-foot support
  margin, clearance and individual foot advance limits remain in effect.
- Each measured cycle advance 15–65 mm, each foot estimated advance at
  least 10 mm, return to nominal joints and lateral drift at most 35 mm.
- Cumulative body advance 60–160 mm and lateral drift at most 35 mm.
  The overall displacement guard remains 0.23 m.
- Final hold: at least ten simulated seconds, advancing synchronized
  joint and pose streams, gaps <=3 s, <=15 mm sampled displacement and
  final four-contact evidence.
- Save per-cycle metrics, planned trajectory, stage and sampled pose
  evidence, pose/clock diagnostics and success or failure JSON.
- Exact success marker: `PASS: RadScout three-cycle unsupported forward walk.`

## Limitations

The “stop” here is the finite end of a planned trajectory and verified
standing hold, not yet a command watchdog or response to /cmd_vel.
Contact-window sampling cannot demonstrate continuous contact or absence
of slipping. The simulation uses idealised position actuators and
ground-truth body odometry; estimated foot locations and COM are not
independently measured force/position data. Dynamic balance, turning,
reversal, autonomous navigation and one-metre trials remain future gates.
This is a simulation-only engineering research experiment, not a hardware
or nuclear deployment control system.

## Owner acceptance

The owner passed the GUI trial: 32.2, 32.3 and 32.2 mm per cycle; cumulative 96.7 mm, lateral 1.5 mm, roll/pitch 0.0002 rad maximum, 197 observations over 10.02 simulated seconds, maximum gap 0.060 s, no reported late/duplicate pose/clock packets. Proceed to [operator-controlled walking](OPERATOR_WALK_CHECKPOINT.md).
