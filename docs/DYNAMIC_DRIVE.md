# v0.11.1 interactive dynamic drive (simulation)

Build and automatically qualify a brief fast input followed by standing and sustained fast restart, forward/reverse, left/right turns, forward-left and reverse-right curves, speed changes, neutral release, SPACE stop service, command loss and a final ten-second standing hold:

```bash
bash scripts/run_acceptance.sh --drive --gui
```

The automated acceptance runs without the operator control panel (the test is the only command publisher). At completion, open the interactive interface:

```bash
bash scripts/launch_drive.sh dynamic
```

Enable drive once, wait for READY, then hold WASD or the arrow keys. A/D turn in the robot's own frame. Hold W+A or S+D for curved motion; release keys or use SPACE to slow to standing. Speed presets request 3/4.5/5.5 cm/s on straights; reverse and curves use narrower bounded requests. This is not exact velocity tracking. Measured velocity is estimated from advancing body pose. A command lease expires after 0.8 wall seconds. The smooth stop ramps over up to 3.2 simulated seconds, followed by at least two simulated seconds of verified standing. No queued command resumes after stopping; release then press to re-arm. Keep the panel focused. Closing the panel ends the isolated simulation session.

To select the proven adaptive quasi-static crawler, close the dynamic session and launch:

```bash
bash scripts/launch_drive.sh crawl
```

Selection is at launch, not a live in-motion switch. This preserves the distinct, validated simulator servo gains and controller ownership. The existing mission launch and v0.10 fixed dynamic qualification remain unchanged. The new command topic is /radscout/dynamic/cmd_vel, with dedicated enable/stop services; the old /cmd_vel is not forwarded into this gait.

The controller generalizes the paired-leg oscillator to signed longitudinal and angular commands, uses body-frame rigid-twist foot placement and measured IMU roll/pitch/height feedback, and streams bounded joint position trajectories. Forward motion retains the original gain, geometry and 0.20 rad tracking limit. Reverse uses direction-specific swing lift and fore/aft body bias; both directions retain the same clearance and stability guards. It runs only on the flat-floor simulation, not on physical hardware or inside the autonomous mission. Evidence is under log/radscout-acceptance or log/radscout-dynamic-drive. Faults pause the simulator. No torque control, obstacle avoidance, emergency-stop safety certification, or real robot readiness is claimed.

## Feedback timing

The interactive loop uses a depth-one joint-state subscriber and aligns independently advancing pose and joint measurements within 25 simulated ms before tracking checks. Missing or unmatched feedback fails closed; the 0.20 rad tracking, 3.1 rad/s measured rate and other limits are unchanged. Evidence now records pose and joint stamps, command and expected positions, worst joint and the failed sample. The v0.11.0 owner log showed multiple rear-left knee tracking peaks near the guard but lacked joint timestamps; this correction addresses an identified timing weakness without assuming it was the sole cause.
