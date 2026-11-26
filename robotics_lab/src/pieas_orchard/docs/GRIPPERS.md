# Orchard tools and mechanics

From a sourced Jazzy workspace, start one orchard instance. Select the tool when the world is generated.

```bash
ros2 launch pieas_orchard orchard.launch.py gripper:=finger start_harvest:=true
# For a separate session with the suction tool
ros2 launch pieas_orchard orchard.launch.py gripper:=suction start_harvest:=true
```

For inspection, omit `start_harvest:=true`. The manual harvest executable reads the tool selected by the live simulator. Each verified placement records that tool in the batch CSV.

## Follow one apple

1. The launch file generates one matching Gazebo world and robot description. In finger mode, fingers.py splits the original binary STL into its saved housing, left and right visible shape groups. The source mesh checksum guards the facet mapping. The link masses, centres of mass and inertias in rg2_inertials.xml are grouped from the corresponding bodies in the original V-REP export. The effective slides approximate the linkage. The visible internal linkage pieces translate with each jaw.
2. Perception estimates the apple centre and radius from RGB-D and LiDAR and assigns its basket from appearance. For suction, the task aims just above the apple. For fingers, the existing tool0 frame near the pad centres aims at the measured fruit centre. Finger IK additionally orients the jaw opening along the row at the four tree waypoints. This leaves clearance toward the woody twig on the far side of each apple. Finger mode seeds joint 2 at +0.55 rad so the open jaws begin clear of the rail end. The URDF joint axes and encoder zero definitions are unchanged. The open pad gap is 52 mm for the 32 mm simulated fruit.
3. Two independently simulated slides close toward the fruit. Their velocity servos apply bounded force each physics step. With contact on both jaws against the same target for 30 ms, the plugin removes the stem constraint. The fingers then carry the fruit through simulated contact and friction. Loss of bilateral contact for over 80 ms during transport clears held and faults the task. The suction mode retains the original fixed tool-to-fruit attachment. Both use a discrete stem-release rule.
4. MoveIt checks the arm, jaws and carried fruit against the orchard planning scene. The task backs away before lifting. Opening the jaws releases the fruit. The task verifies its settled position in the expected basket before counting the pick.

## Actuators, forces and singularities

Arm joint axes, masses, inertias and position, speed and effort limits come from the loaded pieas_control.urdf.in. Joint 1 is linear (metres, m/s, newtons). Joints 2–6 are rotary (radians, rad/s, newton-metres). The existing position trajectory controller drives these axes. The finger motor parameters live in orchard.yaml. Each slide has a 3 N force cap, a 25 mm/s speed target and viscous damping. These are experiment parameters. A physical motor model needs motor constants, gear ratio, efficiency, current limits and measured friction. No motor current or fruit tissue damage can be inferred from these settings alone.

The FYP hardware uses encoder feedback, an IBT-2 driver and a local STM32 position loop for each DC axis. The simulation currently has these mechanical joint-side limits in the original URDF:

| Axis | Joint speed limit | Joint effort limit |
|---|---:|---:|
| Rail, joint 1 | 0.15 m/s | 50 N |
| Rotary joints 2 to 5 | 1.0 rad/s | 10 Nm |
| Wrist, joint 6 | 1.0 rad/s | 2.5 Nm |

The orchard constrains rail travel to ±0.16 m within the model's ±0.50 m limit. To compare a measured rotary joint load with a motor datasheet, divide output torque by gear ratio and transmission efficiency. For a screw-driven slide, multiply linear force by screw lead in metres per revolution and divide by 2π and efficiency to obtain screw torque. Document the actual drive type and ratio before using this calculation for the rail.

Gazebo integrates rigid-body gravity at 9.81 m/s², fruit inertia, contact and friction. A 25 g apple weighs about 0.245 N. Two opposing pads must together supply at least that much upward friction during a stationary hold. Acceleration increases the load. A simulator material coefficient is an input assumption that needs bench measurement.

For each trajectory, dynamics.py differentiates the active tool FK at the planned joint samples. The orchard task constrains XYZ and the direction of the tool axis, leaving wrist yaw free. The scaled Jacobian has five independent task directions. Translational output and rail input are normalized with a 0.20 m reference length. A fifth singular value approaching zero indicates loss of authority in a required task direction. The logged minimum is a diagnostic across the returned points. The existing IK, scene collision and joint-limit checks still govern execution.

While the arm runs, `ros2 topic echo /orchard/state --field data` includes `joint_transmitted_z` at the machine reporting rate. These six readings project Gazebo's simulated joint wrench onto each original local Z axis. The slide uses force in N and the rotary axes use torque in Nm. A null reading indicates missing feedback. These are mechanical joint loads and may include gravity, contact and acceleration; converting them into motor shaft torque or current requires transmission and motor data.

The second diagnostic estimates the static effort needed to support the fruit at the TCP using the vertical row of the translational Jacobian and the fruit weight. It reports rail force followed by five torques. It excludes arm self-weight, transmission losses and acceleration. It is a model prediction, not measured motor torque. The first six-axis arm controller still uses position commands.

## Validation

The orchard workflow runs separate three-basket tests for suction and finger. Read the result for the actual revision before relying on a mode. Review the task log, camera image, detections, basket CSV and tree-contact flag. A rendered model or a successful IK result alone does not establish a physical grasp. Historical suction results are in VALIDATION.md. The orchard background uses procedural branch, foliage and apple geometry. It is a scaled rigid trellis experiment; flexible wind-driven branches, stem fracture forces and bruising require new material data.
