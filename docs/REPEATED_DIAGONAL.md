# v0.5.9 — Repeated forward diagonal stepping

The owner accepted v0.5.8 and all four live workflows passed. This checkpoint repeats the same validated 20 mm forward cycle three times, releasing the initial support only once. The 60 mm nominal travel is deliberately small. All six paired lifts and placements retain the prior transient support and four-foot recovery checks. There is no reset, repositioning, or direct body-motion command between cycles.

## Landing revision

The first repeated CI candidate failed during FR+RL lowering in cycle 1: measured body translation exceeded the unchanged 50 mm local guard. The second candidate shortened the rise/lower to 0.55/0.50 s and passed all five live CI workflows (68 mm forward, 2.4 mm lateral drift). The owner's GUI trial still failed the same guard during the second pair's landing. The earlier CI traces showed the body already near 40 mm from cycle origin at the second lift, leaving limited margin for the landing transient.

The revised repeated-only plan targets 20 mm lift instead of 25 mm, 0.60 s rise and 0.40 s lower to reduce exposure before landing. A 0.50 s rise candidate failed all three CI runs because the contact buffer still reported recent swing-foot contact despite 17–18 mm estimated clearance. Restoring rise duration gives the unchanged contact evidence gate more time to clear; the measured hold still requires the original 0.20 s and 12–45 mm. Preserve 20 mm planned forward placement, 12–45 mm measured clearance, 0.20 s measured hold, and all motion, contact and joint-rate bounds. The previous single-cycle and stationary timings remain unchanged. The failure report records the rejected pose and its cycle-local movement, not just the last verified sample. Three independent headless trials passed (66.9, 67.1 and 67.2 mm world travel); all five regression workflows passed. Owner GUI motion passed (68.5 mm forward, 2.1 mm lateral drift, 10 s stable standing), followed by a background executor shutdown exception. The cleanup revision does not alter gait parameters. The worker spin loop is stopped and joined before any executor guard is destroyed, the final PASS is printed only after clean teardown, and cleanup.json records the result. CI captures stderr and rejects unhandled exceptions. Revised cleanup passed all five CI workflows and the owner GUI trial (68.0 mm forward, 2.2 mm lateral drift, ten-second stable standing, clean shutdown).

## Owner GUI test

Close earlier launches and extract the exact candidate archive into a fresh workspace. Terminal 1:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch radscout_control diagonal.launch.py
```

Wait for standing controllers to activate. Terminal 2 (same workspace):

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=radscout_standing
ros2 run radscout_control check_diagonal_repeated.py
```

Only one motion checker may run. The test releases support, verifies ten seconds of standing, then performs three consecutive eight-stage cycles, each with two diagonal lifts, paired placements and four-foot recoveries. It checks the final unsupported stand for another ten simulated seconds.

Expected final line, only when all acceptance gates pass:

```text
PASS: RadScout unsupported three-cycle forward diagonal walk.
```

Evidence is saved in `log/radscout-diagonal-repeated/run-*/`, including measured cycle endpoints, durations, placements and lift diagnostics. On failure the checker requests a simulator pause; stop the launch and restart a fresh world.

## Acceptance gates

- Retain all [single-cycle](FORWARD_DIAGONAL.md) trajectory, rate, lift clearance, IMU, contact, support-foot drift and recovery requirements.
- Each native model displacement must be 12–35 mm forward, lateral displacement ≤12 mm, height change ≤15 mm, yaw change ≤0.035 rad. Require all four reconstructed feet to advance independently.
- Compare cumulative native displacement from the original pose: 36–105 mm forward, lateral drift ≤20 mm, height change ≤15 mm, yaw change ≤0.065 rad. Require contiguous cycle evidence and all four estimated final foot advances in the same forward range.
- Final standing endpoint must remain within 6 mm and 0.015 rad heading of the last cycle endpoint. The absolute arena is 150 mm; the cycle-local body guard is unchanged.
- The controller, horizontal placement and COM alignment method are unchanged: no geometry, contact, dynamics, or torque-control upgrade. This is bounded, discrete diagonal stepping with recovery pauses, not continuous trotting, sustained two-leg balance or a high-speed gait.
- The dedicated workflow runs the ROS package validation, build, offline tests, and three independent headless Gazebo trials. Earlier single-cycle, transient, balance and teleoperation tests remain regression gates.
