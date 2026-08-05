# Rigid Bending Torque Estimate v1

This experiment reuses the validated hard-only forced-angle trajectory.

- Torque source: `estimated_from_kinematic_inertia_not_measured_drive_torque`
- PhysX measured drive torque available: `False`
- Baseline drive mode: `kinematic_rigid_trajectory`
- Gravity enabled: `False`
- Contacts enabled: `False`
- Silicone enabled: `False`
- Full grasp experiment run: `False`

## Joint Results

| joint | angle range rad | I_eff kg m^2 | max abs torque N m | mean abs torque N m |
|---|---:|---:|---:|---:|
| theta1_part3_to_part4 | -0.523599 to -0 | 0.000151888 | 0.000318113 | 7.48501e-06 |
| theta2_part2_to_part3 | -0.349066 to -0 | 4.75231e-05 | 6.63548e-05 | 1.56129e-06 |
| theta3_part1_to_part2 | -0.349066 to -0 | 6.74557e-06 | 9.41859e-06 | 2.21614e-07 |

## Interpretation

The current validated hard-only baseline prescribes rigid-body transforms. It does not expose a real motor torque readback.
The reported torque is computed from a coarse downstream inertia estimate and finite-difference angular acceleration.
Since gravity, contacts and silicone are disabled here, constant-speed portions of the trajectory require almost no torque in this estimate.

A true actuator torque experiment requires a stable torque-driven articulation or a public reaction-force/drive-effort readback path.

## Outputs

- `joint_torque_estimate.csv`
- `effective_inertia.json`
- `summary.json`
- `torque_vs_angle.png`
- `torque_vs_time.png`
