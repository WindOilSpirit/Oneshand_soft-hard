# Single Finger Bend Torque Report

## Run Result

This run completed one continuous single-joint bend of the existing hybrid finger model.
The driven joint was `theta2_part2_to_part3`, DOF index `1`, with joint axis `Z`.

The commanded trajectory was a smooth bend from `0 deg` to `-30 deg`, followed by a `0.5 s` hold.
The final measured angle was `-29.9972721743 deg`, and the mean angle during the final hold segment was `-29.988762537208803 deg`.
This satisfies the requested `-30 deg +/- 2 deg` success criterion.

The torque channel used was only `Articulation.get_dof_projected_joint_forces`.
The reported raw stage-unit torque was converted using:

`torque_Nm = torque_raw_stage_units * 1.0e-6`

The peak absolute torque was `5.39862327576e-05 N m`, occurring at simulation time `2.966 s`.
The final torque was `-3.38304182515e-09 N m`.
The mean torque during the final `0.5 s` hold was `2.910844929879077e-06 N m`, with standard deviation `3.895657816086107e-06 N m`.

All recorded angle, velocity, and torque values were finite. No NaN or Inf values were detected.
At least one nonzero torque reading was obtained.

## Scene Handling

The source complete-finger USD was:

`assets/hybrid_finger/usd/soft_hard_bending_with_silicone_real_torque_v1.usd`

The working USD used for the successful run was:

`results/validated/single_finger_bend_torque/single_finger_bend_torque_scene_rigid_fallback.usd`

The ping-pong ball was found and removed before the successful run.
Removed prim paths:

- `/World/FixedPingPongBall`
- `/World/Materials/FixedPingPongBallOrange`
- `/World/Materials/FixedPingPongBallOrange/PreviewSurface`

No additional silicone bottom fixing structure was removed.

Silicone physics was disabled for the successful run. The first silicone-enabled attempt failed because the articulation physics tensor entity was not valid, and a subsequent Isaac Sim/PhysX/Fabric path was unstable. Following the requested failure handling rule, the successful result was produced with the simplest rigid-finger fallback while keeping the existing full finger rigid links, revolute joints, articulation, and joint drive.

## Physics Settings

- `metersPerUnit`: `0.001`
- `kilogramsPerUnit`: `1.0`
- `gravityMagnitude`: `0`
- `physics_dt`: `0.002 s`
- `physics_frequency`: `500 Hz`
- rigid-link gravity: disabled
- physical stepping during the bend trajectory: `SimulationManager.step(steps=1)`

## DOF Mapping

All DOFs read from the articulation:

- index `0`: `theta1_part3_to_part4`
- index `1`: `theta2_part2_to_part3`
- index `2`: `theta3_part1_to_part2`

Driven DOF:

- name: `theta2_part2_to_part3`
- index: `1`
- joint path: `/World/soft_hard_geometry/Joints/theta2_part2_to_part3`
- axis: `Z`

## Output Files

The per-step CSV contains `1751` data rows plus the header.
The first recorded row is at simulation time `0.506 s`, with target angle `0 deg`, actual angle `0 deg`, and torque `0 N m`.
The final recorded row is at simulation time `4.006 s`, with target angle `-30 deg`, actual angle `-29.9972721743 deg`, raw torque `-0.00338304182515`, and converted torque `-3.38304182515e-09 N m`.

Generated files:

- CSV: `results/validated/single_finger_bend_torque/single_bend_torque.csv`
- summary JSON: `results/validated/single_finger_bend_torque/summary.json`
- angle plot: `results/validated/single_finger_bend_torque/angle_vs_time.png`
- torque plot: `results/validated/single_finger_bend_torque/torque_vs_time.png`

## Measurement Note

This is an Isaac Sim simulated joint torque readout from `Articulation.get_dof_projected_joint_forces`.
It has not been independently torque-calibrated.
