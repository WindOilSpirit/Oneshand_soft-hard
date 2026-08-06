# Bending Torque With Silicone Surrogate v1

This run uses the same forced-angle trajectory as the rigid torque estimate.
It adds Ecoflex 00-10 v1 material values through a simple beam/inertia surrogate.

- PhysX Volume Deformable run: `False`
- Measured PhysX drive torque available: `False`
- Full grasp experiment run: `False`
- Torque source: `estimated_rigid_inertia_plus_silicone_beam_surrogate_not_measured_drive_torque`

## Material

- density: 1040.0 (lab_approximate_material_table)
- youngsModulus: 55000.0 (lab_approximate_material_table)
- poissonsRatio: 0.41999998688697815 (lab_approximate_material_table)
- staticFriction: 1.0 (estimated_initial_value)
- dynamicFriction: 0.800000011920929 (estimated_initial_value)
- elasticityDamping: 0.10000000149011612 (estimated_initial_value)

## Joint Results

| joint | k_theta N m/rad | silicone inertia kg m^2 | max total N m | max elastic N m | max rigid N m |
|---|---:|---:|---:|---:|---:|
| theta1_part3_to_part4 | 0.232579 | 4.947e-05 | 0.121779 | 0.121778 | 0.000318113 |
| theta2_part2_to_part3 | 0.269183 | 1.57994e-05 | 0.0939627 | 0.0939625 | 6.63548e-05 |
| theta3_part1_to_part2 | 0.272073 | 4.00087e-06 | 0.0949714 | 0.0949714 | 9.41859e-06 |

## Limitations

This is not a substitute for the future silicone Volume Deformable test.
It does not model local attachment stress, tet inversion, contact, self-contact, or nonlinear silicone deformation.
Friction is not used because this experiment has no external contact.
