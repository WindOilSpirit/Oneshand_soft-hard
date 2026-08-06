# Contact Exploration Final Report

## Scope

- Scene target: single hardware visual assembly plus one Volume Deformable silicone.
- Contact forms are reported as contact_only, filtered, attachment, kinematic_boundary, or hybrid. Kinematic boundary is diagnostic only and is not treated as real contact.
- Static friction is recorded in material settings, but only dynamicFriction was scanned for PhysX deformable contact conclusions.

## Version and Topology

- Isaac Sim: 6.0.1
- Kit: 110.1.2+production.326809.f9bf0dda.gl
- PhysX module: /root/autodl-tmp/conda_envs/isaacsim6/lib/python3.12/site-packages/isaacsim/extscache/omni.physx-110.1.13+110.1.2.lx64.r.cp312.u7f4/omni/physx/__init__.py
- Physics backend at version audit: {'SimulationManager_backend': 'numpy', 'SimulationManager_device': 'cpu', 'physics_cuda_device_setting': 0, 'physx_gpu_enabled_setting': False}
- Stage GPU dynamics enabled: True
- Deformable API: from isaacsim.core.experimental.prims import DeformablePrim
- Deformable root: /World/HybridFingerSilicone/SiliconeDeformable
- Simulation TetMesh: 176 nodes, 450 tets, median edge 0.013000018334325432 m.
- Collision mesh: 2789 vertices, 5902 triangles, median edge 0.0018114519160100794 m.
- Effective deformable colliders: 1; duplicate collider detected: False.
- Render mesh has CollisionAPI: False; old trajectory-driven visual silicone visible: False.
- Collision mesh closed: {'closed': False, 'non_manifold_or_boundary_edge_count': 147, 'edge_count': 8702}.

## Initial Geometry

- silicone_collision_vs_base: min separation 6.957716520399221e-05 m, penetration unavailable, bbox overlap 0.02 m, initial contact count 2.
- silicone_collision_vs_part1: min separation 0.0004937782348911871 m, penetration unavailable, bbox overlap 0.015992131233215332 m, initial contact count 0.
- silicone_collision_vs_part2: min separation 0.00043581090640724057 m, penetration unavailable, bbox overlap 0.018000036239624023 m, initial contact count 0.
- silicone_collision_vs_part3: min separation 0.00023053395611655745 m, penetration unavailable, bbox overlap 0.016891031265258788 m, initial contact count 0.
- silicone_collision_vs_part4: min separation 0.00026133127465365096 m, penetration unavailable, bbox overlap 0.015996254920959473 m, initial contact count 0.

No positive penetration depth could be computed because the deformable collision mesh is not closed; bounding-box overlaps are therefore risk flags, not proof of solid penetration.

## Experiment Results

- Stable to -30 deg: 20 final phases.
- Static initialization failures: 9 cases.
- Friction scan final hold torque values: 0.0009531742682229407. Dynamic friction did not measurably change theta2 torque in the current data.
- Offset scan final phases completed: 6/6; torque curves remained effectively identical.
- Part2 collider scan static failures: 5/5. All tested approximations failed at t=0.
- Attachment scan static statuses: {'A00_root_small': 'completed', 'A01_root_medium': 'completed', 'A02_root_large': 'completed'}.
- Attachment node validation counts: {'A00_root_small': 2, 'A01_root_medium': 3, 'A02_root_large': 12}.
- Hybrid H00 status at -30 deg: completed; H01/H02 fail when part2 is added.
- Filter scan static statuses: {'F00_base_contact_part1_filtered': 'completed', 'F01_base_filtered_part1_contact': 'completed', 'F02_base_contact_part1_contact_joint_zone_filtered': 'failed'}.

## Required Questions

1. Current supported/used contact forms: contact_only, attachment via masked auto attachment, hybrid through base attachment plus selected rigid colliders, and kinematic_boundary diagnostic. filtered is represented by omitting that rigid collider pair.
2. Initial-intersection failures: exact positive penetration is unavailable because the silicone collision mesh is open, but bbox overlap exists against base and all links. part2 and base+part1 failures are consistent with initial contact/collider conflict.
3. Duplicate colliders: none found; one deformable collision mesh is active.
4. part2 collider approximation: current, meshSimplification, convexDecomposition, SDF low, and SDF medium all fail at t=0, so part2 failure is not resolved by approximation alone.
5. attachment nodes/filtering: masked attachment creation runs and static initialization passes for A00-A02, but actual node indices from the PhysX auto attachment are not exposed in the current wrapper. The K00 mask was corrected to select the root simulation ring; K00 still fails when part2 contact is present.
6. dynamic friction: no measurable sliding/torque change was observed across mu=0, 0.2, 0.5, 0.8, 1.2 or combine modes in the recorded projected torque.
7. contact impulse feedback: raw contact impulse is unavailable in this wrapper, and projected torque curves are identical across contact variations, so feedback to theta2 is not proven.
8. kinematic vs real attachment/contact: K00 prescribes root nodes and is diagnostic only; it failed with part2 contact and cannot prove physical reaction torque.
9. most stable physical hybrid: H00_root_attachment_part1_contact is the most stable tested hybrid. It avoids part2, reaches -30 deg, and keeps one hardware set plus one deformable.
10. qualification for formal -30 deg rendering: not yet. H00 is numerically stable, but success criteria requiring nonzero contact impulse, measured deformable node deformation, render skinning verification, and torque feedback are not satisfied by the current instrumentation.

## Output Files

- comparison.csv
- torque_angle_comparison.png
- contact_impulse_comparison.png
- node_displacement_comparison.png
