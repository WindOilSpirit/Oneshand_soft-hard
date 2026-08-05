# Soft-Hard Interface Modeling Decision

Date: 2026-07-18

## Physical Interface

The hard finger surface is rough/uneven, and the silicone inner surface is fitted to it with no clearance.

Under this condition, the interface should not be modeled as free sliding contact. The physical behavior is closer to an embedded, bonded, or mechanically interlocked interface: the silicone boundary near the hard surface follows the hard structure with little or no slip.

## Rejected Paths

- Raw sliding contact on the imported hard CAD was tested and is numerically unstable at t=0. The zero-gap rough interface plus convex collision approximation creates excessive contact/depenetration constraints.
- Native deformable attachment modes were also tested and failed at t=0 with non-finite articulation positions.

Archived failed runs:

- `failed_theta2_5deg_contact_sliding_part2_only`
- `failed_theta2_5deg_manual_sparse_bond_part3_part2`
- `failed_theta2_5deg_delayed_sparse_bond_part3_part2`
- `failed_theta2_5deg_kinematic_boundary_cpu_tensor_unavailable`

## Selected Path

Use a kinematic boundary condition on silicone simulation nodes near the hard interface:

- no hard-soft collision contact
- no PhysX attachment constraints
- selected silicone volume nodes follow the corresponding hard link transform
- silicone remains a PhysX volume deformable body

This is the most appropriate stable approximation for the current CAD because it avoids solving microscopic zero-clearance rough contact directly.

## Validation Run

Command profile:

- `BENDING_REAL_TORQUE_INTERFACE_MODEL=kinematic_boundary`
- `BENDING_REAL_TORQUE_ATTACH_PARTS=part3,part2`
- target: `theta2_part2_to_part3 = -5 deg`, theta1/theta3 = `0 deg`
- physics dt: `0.001 s`
- duration: `3.0 s`

Result archive:

- `completed_theta2_5deg_kinematic_boundary_part3_part2`

Summary:

- status: `completed`
- NaN/Inf: `false`
- kinematic boundary nodes:
  - part3: 4 nodes
  - part2: 4 nodes
- final theta2 commanded: `-4.999999855 deg`
- final theta2 actual: `-4.990784649 deg`
- final theta2 error: `0.009215206 deg`

## Limitations

This current implementation is one-way boundary driving: hard-link motion drives selected silicone nodes. It is suitable for stable silicone deformation/boundary-following validation, but it does not yet feed silicone reaction forces back into the rigid articulation torque. A two-way load-transfer model should use a simplified smooth proxy interface, external FEM coupling, or a custom force aggregation layer.
