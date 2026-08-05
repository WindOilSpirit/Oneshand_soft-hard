# v5h Official Coupon Rebuild

## Scope

Coupon + simple Box only. Full finger bending and formal torque experiments were not run.

## Schema Comparison

- C00_success_official: schemas=`['OmniPhysicsDeformableBodyAPI', 'OmniPhysicsBodyAPI', 'OmniPhysicsVolumeDeformableSimAPI', 'PhysicsCollisionAPI', 'MaterialBindingAPI']`, surface_indices=`12`, surface_triangles=`12`, points=`8`, tets=`5`.
- C10_failed_custom: schemas=`['OmniPhysicsDeformableBodyAPI', 'OmniPhysicsBodyAPI', 'OmniPhysicsVolumeDeformableSimAPI', 'PhysicsCollisionAPI', 'MaterialBindingAPI', 'PhysxBaseDeformableBodyAPI']`, surface_indices=`12`, surface_triangles=`12`, points=`8`, tets=`5`.

## H00 Rebuild

- USD: `/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_plate_v5h_H00_official_rebuilt_custom_coupon.usd`.
- Official helper: `omni.physx.scripts.deformableUtils.set_physics_volume_deformable_body`.
- Helper ok: `True`.
- Nodes / tets: `8` / `5`.
- Surface triangles: `12`.
- Manual/computed surface match as sets: `True`.

## Retest

- Condition: `2mm_gap_50mm_s_500Hz_zero_gravity`.
- Initial gap: `2.0` mm.
- First velocity-change step: `6`.
- Final mean velocity: `-14.86686110496521` mm/s.
- Maximum penetration: `1.5114113092422485` mm.
- Maximum relative deformation: `1.0786801442437903e-05` mm.
- Exact-step callback validation: `True`.
- Pass: `True`.
