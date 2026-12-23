# ADR 0001 — Simulation platform and staged development

**Status:** Accepted as the initial design baseline  
**Date:** 2026-12-23

## Context

RadScout targets a reproducible quadruped simulation for remote inspection research. The reference environment is an Ubuntu laptop without a known dedicated GPU, and the earlier prototype has not demonstrated complete live simulation and locomotion acceptance.

## Decision

Use Ubuntu 24.04, ROS 2 Jazzy and Gazebo Harmonic first. This is the supported combination described in the [Gazebo ROS installation documentation](https://gazebosim.org/docs/harmonic/ros_installation/). Start with an original, lightweight model and simple world. Preserve the earlier prototype on `archive/v0.1-prototype`; rebuild the default branch in small, verified increments. Establish hardware/graphics measurements before choosing rendering and performance settings.

## Consequences

- Initial development does not need a proprietary quadruped SDK or AI API key.
- Package builds, sensor rendering and dynamic stability still require actual verification.
- Other simulators may be compared later using explicit benchmark criteria; no second simulator dependency is introduced yet.
- Prior work remains accessible for reviewed reuse, not presumed correct.
