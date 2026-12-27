# Continuous diagonal gait (simulation qualification)

The validated v0.9.2 crawl remains the default inspection mission. This new opt-in trial isolates continuous paired-leg locomotion before connecting it to navigation, teleoperation or obstacle avoidance. It uses the original RadScout model, joint position controller and ideal simulated IMU. The new outer loop is not an effort-controlled whole-body controller.

* Diagonal pairs FL/RR and FR/RL switch with 65% stance duty and 1.6 s period. Smooth Hermite swing X trajectory matches stance velocity at transition, with a smooth vertical lift. There is no stationary balance hold between pairs.
* Two-cycle acceleration, four steady cycles, two-cycle deceleration and 10 s measured final standing hold. Feedforward COM alignment and bounded PD attitude trim use live IMU attitude and gyro; bounded height trim uses simulated pose. The swing leg target compensates measured body attitude vertically, with a bounded filtered trim; rear swing has 36 mm planned lift and an 18 mm forward body bias to improve support alignment. Dynamic-only simulated position gain is 0.18; the crawl servo stays at 0.10. Command samples update with the simulation clock and a 60 ms look-ahead.
* Initial and final native Gazebo pose corroborated with streamed pose, support released once. Qualification requires eight observed paired lift/contact intervals during steady motion, joint tracking, body height, attitude, two or more fresh contact observations, bounded trajectory and stable final standing. Estimated foot heights use measured joint positions and body pose; contact absence is not proof of lift.
* Experimental design joint rates are below the URDF 3 rad/s joint velocity limit; rate limit 2.65 rad/s applies to this mode only. Existing crawl limits remain unchanged. Qualification requires 50 mm/s measured steady speed and 25 mm/s native whole-trial average, never inferred from command speed.

Run the combined offline/build and dynamic test:

```bash
bash scripts/run_acceptance.sh --dynamic --gui
```

The default command is 0.055 m/s. The 0.065 m/s alternative is experimental and not qualified (the initial trial exceeded the unchanged tracking limit); use the default for acceptance. Actual speed depends on physics and must be measured. To exercise the already qualified inspection mission, run `bash scripts/run_acceptance.sh --gui` instead. Do not run the two worlds simultaneously.

No sensor or collision changes, no floating-base teleportation or added external propulsion. This test does not certify dynamic obstacle handling, arbitrary commanded velocity tracking, turning, crawl-to-trot transitions or real robot safety. Those are integration tasks after free-base qualification.
