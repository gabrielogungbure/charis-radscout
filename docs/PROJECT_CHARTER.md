# Project charter

## Purpose

Investigate how physically grounded robotic control, multisensor perception and constrained autonomy can support repeatable remote inspection experiments in a fictional industrial environment. The long-term research direction is Physical AI for challenging environments; a credible simulation baseline comes first.

## Problem statement

A mobile quadruped must maintain a stable posture, perceive its surroundings, navigate and produce traceable inspection data. The research must distinguish successful algorithms in isolation from behavior observed under simulated physics.

## Scope

- Original four-legged model, with a target of three actuated joints per leg.
- Physics-based simulation in a simplified, fictional industrial hall.
- Standing, controlled walking, bounded velocity commands and stopping.
- Simulated IMU, LiDAR, odometry and optional camera.
- Spatial mapping, synthetic inspection measurements, supervised waypoint missions and reproducible evaluation.
- Later research into constrained, high-level Physical AI decisions; learned outputs must not bypass motion supervision.

## Non-goals

No real nuclear site geometry, plant credentials, employer IP, physical robot drivers, calibrated radiation measurements, radiation-hardening claims, certified interlocks or permission to deploy in a real hazardous environment. Real-world transfer is a separate engineering and regulatory project.

## Reference platform

Ubuntu 24.04, ROS 2 Jazzy and Gazebo Harmonic. Python is preferred for initial analysis and orchestration; C++ is introduced if profiling or ROS integration justifies it. Actual processor, memory, graphics capability and simulator performance will be measured before acceptance.

## Definition of success

A fresh environment can reproduce documented build and simulation instructions. Each milestone has objective exit criteria, evidence linked to a commit and a passing review. Final simulated inspection missions are repeatable and failure cases are reported. No performance, safety or deployment claim is made without supporting evidence.

The project owner is Gabriel Ogungbure.
