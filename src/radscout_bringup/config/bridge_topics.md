# Simulator interface contract

Only Gazebo-to-ROS sensor/clock bridges are enabled. The embedded gz_ros2_control controller manager owns position commands; no direct Gazebo pose or velocity command bridges exist.

| ROS topic | Data |
|---|---|
| /clock | simulation time |
| /radscout/imu | IMU orientation and motion |
| /radscout/scan | synthetic 360-degree Gazebo LiDAR |
| /radscout/odom_raw | Gazebo ground-truth odometry |
| /radscout/odom | frame-normalised ground-truth odometry |
| /radscout/camera/image_raw | optional low-resolution RGB camera |
| /joint_states | simulated actuator state |
| /radscout/cmd_vel | manual input |
| /radscout/mission/cmd_vel | mission input |
| /radscout/cmd_vel_safe | bounded supervisor output |
| /position_controller/commands | ordered 12 joint positions |
| /radscout/radiation/sample | synthetic survey sample |
| /radscout/radiation/markers | RViz sampled field overlay |
