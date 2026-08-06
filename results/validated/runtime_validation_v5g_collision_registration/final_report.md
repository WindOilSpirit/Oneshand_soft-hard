# v5g Collision Registration Audit

- PhysicsScene count: `1`.
- PhysicsScene paths: `['/World/PhysicsScene']`.
- Coupon simulationOwner: `['/World/PhysicsScene']`.
- Plate simulationOwner: `['/World/PhysicsScene']`.
- GPU dynamics: `[True]`.
- Device: `cuda:0 requested via SimulationManager`.
- deformableBodyEnabled: `True`.
- body-level kinematicEnabled: `False`.
- coupon collisionEnabled: `True`.
- plate collisionEnabled: `True`.
- FilteredPairs involving coupon: `[]`.
- CollisionGroup table: `<pxr.UsdPhysics.CollisionGroupTable object at 0x7f7198f09080>`.
- Material physics binding: `/World/Materials/Ecoflex_v5g`.
- Density: `unavailable`.

## Control Matrix

- C00_official_deformable_official_plate: success=`True`, firstApproach=`22`, firstVelocityChange=`6`, minGap=`-1.5114113092422485`, maxPenetration=`1.5114113092422485`, finalVelocity=`-14.86686110496521`, sceneQueryHit=`False`.
- C01_official_deformable_v5f_plate: success=`True`, firstApproach=`22`, firstVelocityChange=`6`, minGap=`-1.5114113092422485`, maxPenetration=`1.5114113092422485`, finalVelocity=`-14.86686110496521`, sceneQueryHit=`False`.
- C10_custom_coupon_official_plate: success=`False`, firstApproach=`18`, firstVelocityChange=`None`, minGap=`-4.000149726867676`, maxPenetration=`4.000149726867676`, finalVelocity=`-49.999659061431885`, sceneQueryHit=`False`.
- C11_custom_coupon_v5f_plate: success=`False`, firstApproach=`18`, firstVelocityChange=`None`, minGap=`-4.000149726867676`, maxPenetration=`4.000149726867676`, finalVelocity=`-49.999659061431885`, sceneQueryHit=`False`.
- M0_density_binding: success=`False`, firstApproach=`18`, firstVelocityChange=`None`, minGap=`-4.000149726867676`, maxPenetration=`4.000149726867676`, finalVelocity=`-49.999659061431885`, sceneQueryHit=`False`.
- M1_explicit_mass: success=`False`, firstApproach=`18`, firstVelocityChange=`None`, minGap=`-4.000149726867676`, maxPenetration=`4.000149726867676`, finalVelocity=`-49.999659061431885`, sceneQueryHit=`False`.

- First successful collision case: `C00_official_deformable_official_plate`.
- Root cause: `v5f/custom authoring or plate variant should be compared against C00.`.
