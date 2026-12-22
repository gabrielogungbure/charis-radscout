# Development roadmap

1. **v0.1.0 integration candidate (this commit):** original 12-joint model, light training hall, simulated control/sensors, supervisory and experimental mission stack. Finish target-machine acceptance tests before claiming successful walking.
2. **v0.2 locomotion:** fix model/import/controller issues, use foot contact feedback, tune standing and slow crawl, measure stability; implement state estimation and contact-aware impedance or torque-aware control where justified by simulation.
3. **v0.3 navigation:** validate 2D SLAM, introduce Nav2-compatible gait command interface, recovery behaviours, terrain awareness, and repeatable test worlds.
4. **v0.4 inspection:** structured inspection waypoint definitions, obstacle-aware sampling routes, RGB-D/thermal sensor experiments and reproducible synthetic survey benchmarks.
5. **v0.5 Physical AI:** investigate constrained high-level mission reasoning; trained perception / adaptive policies evaluated in simulation. Never allow free-form AI to directly drive actuators.
6. **Later:** compare alternative physics engines and real-robot interface options. Any deployment requires separate qualified controls, safety engineering, calibrated sensors and site-specific assessment.
