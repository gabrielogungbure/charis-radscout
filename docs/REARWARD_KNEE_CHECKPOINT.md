# v0.4.8.1 — Rearward knee configuration

## Rationale

On 24 December 2026 the owner confirmed all directional GUI manoeuvres
worked, and noted that the nominal knees projected forward compared with
the rearward knee orientation in the reference photograph of Spot.
The original +X front convention is correct and remains unchanged.
The change is a deliberate mechanical configuration revision, not a
claim that the previous quadruped configuration was invalid.

| Quantity | v0.4.8 | v0.4.8.1 |
|---|---:|---:|
| Nominal hip pitch (rad) | -0.55 | +0.55 |
| Nominal knee (rad) | +1.10 | -1.10 |
| Hip pitch limits (rad) | -1.20 to +1.00 | -1.00 to +1.20 |
| Knee limits (rad) | +0.05 to +2.20 | -2.20 to -0.05 |
| Knee X relative to hip (mm) | +104.54 | -104.54 |
| Nominal base-to-foot-bottom (m) | 0.35937 | 0.35937 |

Thigh and shank each remain 0.20 m long. For pitch p and knee k, knee X
relative to its hip is -0.20 sin(p) and foot X is
-0.20 sin(p) - 0.20 sin(p+k). Mirroring both angles leaves the nominal
foot X offset at zero; vertical projected lengths and left/right roll
angles are unchanged. Link inertias, body dimensions, joint axes and
names remain unchanged. The actual world-frame COM and contact
dynamics may differ. The blue front face remains +X, front hips at
+0.17 m and rear hips at -0.17 m. Do not swap leg identities or reverse
the commanded velocity when changing the knee branch.

Analytic IK selects the knee solution sign from nonzero single-branch
URDF limits; ambiguous or singularity-spanning limits are rejected.
No limits are clipped. Fixed-base flexion commands are mirrored too.
The full-body COM planner recomputes its estimate from the same URDF.
No controller, velocity limit, contact gate or travel tolerance is relaxed.

## Offline evidence

95 unittest cases pass, including nominal knee position, footprint
equivalence with the original branch, FK/IK round trips, ambiguous
branch rejection, and every existing gait profile and speed preset.
Offline fixture planned minimum support margins (not live measurements):

| Profile | Estimated minimum (mm) |
|---|---:|
| Short | 59.77 |
| Wide | 60.24 |
| Long | 60.42 |
| Reverse | 54.59 |
| Left | 59.02 |
| Right | 51.57 |

All exceed the existing 25 mm planned acceptance threshold. All planned
speed profiles retain the 1.2 rad/s segment bound. Live simulation must
still verify joint tracking, floor contacts, native Gazebo displacement,
heading, post-motion stable holds and stop/resume behaviour.

## Local validation

Extract the exact revised source into a new workspace. Close earlier
launches, then build in a fresh terminal:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch radscout_control walk.launch.py profile:=wide speed:=normal gui_engine:=ogre
```

Wait for READY and inspect the knee orientation from the side while
supported. Click Run and confirm physical travel in the forward direction,
the existing 45–56 cm acceptance interval for the wide profile, all
eight cycles and COMPLETE — Stable standing verified. Then restart for
long, reverse, left and right profiles, one launch at a time. Do not use
fast directional modes until the normal geometry checks pass. CI includes
expanded-URDF checks and the unchanged full locomotion suite.

## Subsequent acceptance

[Full CI passed](https://github.com/gabrielogungbure/charis-radscout/actions/runs/51626537189),
including expanded URDF, fixed-base, stop/resume, reverse, both turns,
one-metre Normal/Fast and short/wide courses. Owner GUI trial: 51.8 cm
native travel, -2.7 mm lateral drift, 8/8 wide/normal cycles, stable standing.
This is the accepted baseline for [v0.4.9](TELEOP_CHECKPOINT.md).

## Next model architecture

The simple RadScout is the reproducible research reference. After v0.4.9
bounded teleoperation, evaluate the publicly available ROS 2 Spot
description (https://github.com/rai-opensource/spot_description) or another
appropriately licensed model, including a review of mesh rights, inertias,
joint/actuator dynamics, collision geometry, frame conventions and
Gazebo Harmonic compatibility. A description alone is not a simulation
controller. Keep it separate until physics validation is complete;
do not claim vendor hardware compatibility or transfer the existing IK
to a different geometry without revalidation. Sensor integration follows
the model decision. MIT licensing of RadScout does not override third-party
asset licences. No Spot assets are included in this checkpoint.
