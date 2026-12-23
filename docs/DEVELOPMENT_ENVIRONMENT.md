# Development environment baseline

Complete this checklist before implementing v0.1. Run the read-only commands in the reference Ubuntu terminal. Record the date, host model, versions and output locally; do not publish serial numbers, machine identifiers or credentials.

```bash
lsb_release -a
lscpu | grep -E '^Model name:|^CPU\(s\):|^Architecture:'
free -h
lspci | grep -Ei 'VGA|3D|Display'
glxinfo -B
df -h /
```

If `glxinfo` is unavailable, record that and install the appropriate tools only after reviewing the baseline. Never assume graphics performance from the GPU name alone.

Target setup:
- Ubuntu 24.04 LTS.
- ROS 2 Jazzy from the [official installation guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html).
- Gazebo Harmonic via the [official ROS/Gazebo instructions](https://gazebosim.org/docs/harmonic/ros_installation/).
- Verify colcon, rosdep and Python 3 after installation.

Do not add additional simulators, GPU drivers or machine-learning stacks during the first setup. A reproducible, minimal environment is the first aim.
