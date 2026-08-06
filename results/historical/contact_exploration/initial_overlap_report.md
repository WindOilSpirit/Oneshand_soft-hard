# Initial Silicone-Hardware Collision Audit

Stage meters per unit: 0.001
Silicone collision source used: `/World/HybridFingerSilicone/SiliconeDeformable/collision_mesh`
Silicone collision candidate count: 1

## Positive Penetrations

- None computed. For this asset, exact signed penetration is unavailable because the silicone collision mesh is not closed.

## Bounding-Box Overlap Risks

- silicone_collision_vs_base: bbox_overlap_depth_m=0.02, penetration_method=unavailable_silicone_collision_mesh_not_closed
- silicone_collision_vs_part1: bbox_overlap_depth_m=0.015992131233215332, penetration_method=unavailable_silicone_collision_mesh_not_closed
- silicone_collision_vs_part2: bbox_overlap_depth_m=0.018000036239624023, penetration_method=unavailable_silicone_collision_mesh_not_closed
- silicone_collision_vs_part3: bbox_overlap_depth_m=0.016891031265258788, penetration_method=unavailable_silicone_collision_mesh_not_closed
- silicone_collision_vs_part4: bbox_overlap_depth_m=0.015996254920959473, penetration_method=unavailable_silicone_collision_mesh_not_closed

## Pair Summary

- silicone_collision_vs_base: min_separation_m=6.957716520399221e-05, penetration_depth_m=, bbox_overlap_depth_m=0.02, initial_contact_point_count=2
- silicone_collision_vs_part1: min_separation_m=0.0004937782348911871, penetration_depth_m=, bbox_overlap_depth_m=0.015992131233215332, initial_contact_point_count=0
- silicone_collision_vs_part2: min_separation_m=0.00043581090640724057, penetration_depth_m=, bbox_overlap_depth_m=0.018000036239624023, initial_contact_point_count=0
- silicone_collision_vs_part3: min_separation_m=0.00023053395611655745, penetration_depth_m=, bbox_overlap_depth_m=0.016891031265258788, initial_contact_point_count=0
- silicone_collision_vs_part4: min_separation_m=0.00026133127465365096, penetration_depth_m=, bbox_overlap_depth_m=0.015996254920959473, initial_contact_point_count=0

## Joint/Helper Collision Prims

- No joint/helper collision prims found with CollisionAPI in this audit stage.

## Notes

- This audit uses geometry and collision schema data, not render mesh visual inspection.
- Positive penetration is reported separately and must be resolved before treating a contact experiment as physically valid.
- Collision contact points are approximated from mesh vertex distances at the configured contact offset; raw solver contacts are recorded during dynamic scans.
