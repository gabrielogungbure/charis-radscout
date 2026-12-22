# Charis RadScout architecture

## Data and control flow

```text
Gazebo Harmonic world
    ├─ simulated joint interfaces ─── gz_ros2_control ─── /joint_states
    │                                   ▲
    │                          /position_controller/commands
    │                                   │
    │                     analytic IK + crawl gait (50 Hz)
    │                                   ▲
    │                          /radscout/cmd_vel_safe
    │                                   │
    │                           simulation supervisor
    │                      ┌────────────┴────────────┐
    │                 manual Twist             mission Twist
    │                                           ▲
    └─ clock / LiDAR / IMU / pose / RGB ─ bridge ─ state adapter
                                             │    ├─ odom → base_link TF
                                             │    ├─ normalised sensors
                                             │    └─ synthetic survey field
                                             │              │
                                             └─ waypoint survey state machine
                                                       │
                                             CSV / JSONL / RViz markers
```

Only incoming sensor/clock Gazebo Transport bridges. Joint commands are sent via the embedded simulated controller manager. There is no adapter for physical robot control. The supervisor is an engineering research mechanism, not a real E-stop or safety PLC.

### Geometry and conventions

SI metres/radians; ROS REP-103-style forward x, left y, up z. Four hip origins at x ±0.205 m, y ±0.145 m. Each leg has roll about x, thigh pitch and knee pitch about y, and 0.20 m upper/lower links. Nominal foot location relative to hip is (0, ±0.05, −0.34). Mass, inertia, damping and geometry are approximate design assumptions. Joint command order FL, FR, RL, RR × hip, thigh, knee. Forward and inverse kinematic tests compare the same analytic convention; they do not prove simulator stability.

### Control and mission

- Gait: 1.8 s cycle, 0.80 duty, at most one nominal swinging leg; smooth bounded stride and lift, modest support-shift heuristic, IMU tilt adjustment. Position commands limited by joint and slew bounds. Open-loop crawl is experimental; gait stability and velocity tracking require Gazebo tuning.
- Supervisor: disabled at startup, explicit enable, mutually exclusive manual or mission input; invalid/stale sensor or excessive tilt latches stop. Stale command becomes zero. LiDAR sector limits inhibit directions; no certified collision protection.
- Mission: start only with mission mode enabled and fresh synthetic sensor/odom/LiDAR. Track ordered waypoints, dwell, then return towards start. Abort on loss of telemetry, threshold, limited progress or timeout. A reactive detour is not complete obstacle avoidance.
- Odometry: Gazebo model ground truth, not wheel/leg odometry, SLAM or real state estimation. The adapter publishes consistent odom/base_link and sensor frames based on model definitions; test imported sensor frame orientation in Gazebo/RViz.
- Survey: Gaussian spatial peaks with bounded pseudo-random noise, arbitrary dimensionless index. Sample positions are calculated from the simulated sensor mount and odometry; grid mean is an illustrative colour overlay. No isotope, attenuation, shielding, dose or exposure calculations.

## Future abstraction points

Implement a contact-aware locomotion/state estimator and hardware abstraction, then calibrated sensor processing, proper Nav2 integration with a gait-aware controller, independent mission validation, and learned Physical AI modules only after reproducible simulation benchmarks. Compare modern Gazebo with Isaac Sim or other platforms using the same ROS interfaces later. No real nuclear operational procedures are encoded.

## Reference documentation

- [ROS 2 Jazzy Ubuntu installation](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
- [Gazebo Harmonic ROS compatibility](https://gazebosim.org/docs/harmonic/ros_installation/)
- [Gazebo sensors](https://gazebosim.org/docs/harmonic/sensors/)
- [ROS/Gazebo integration](https://gazebosim.org/docs/harmonic/ros2_integration/)
- [Jazzy gz_ros2_control](https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html)
- [Jazzy position controllers](https://control.ros.org/jazzy/doc/ros2_controllers/position_controllers/doc/userdoc.html)
- [Gazebo Sim 8 OdometryPublisher](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1OdometryPublisher.html)
