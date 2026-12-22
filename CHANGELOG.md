# Changelog

## Unreleased
- Adopted the MIT License and aligned all ROS package metadata.
- Updated CI to retrieve the immutable triggering commit via the GitHub archive API, independent of Git object format; use system Python consistently for offline tests.

## 0.1.0 — 2026-12-22
- Created original 12-actuator Xacro, self-contained mock inspection hall and controller/bridge configuration.
- Added analytic IK, rate-limited experimental crawl, simulated supervision, synthetic survey field and supervised waypoint mission.
- Added RViz and optional SLAM launch, Ubuntu bootstrap scripts, passive integration probe, 26 offline tests, documented acceptance procedure.
- Runtime Gazebo/ROS integration is pending on the target Ubuntu machine.
