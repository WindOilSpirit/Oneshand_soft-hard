# v5n Prismatic Plate Coupon Compression

Scope: H00 coupon + v5m G04 acceleration-drive MovingPlate only. Joint force fields, if present, are uncalibrated_candidate_only.

## Direct Observations
- H00 appliedSchemas: `['OmniPhysicsDeformableBodyAPI', 'OmniPhysicsBodyAPI', 'OmniPhysicsVolumeDeformableSimAPI', 'PhysicsCollisionAPI', 'MaterialBindingAPI']`.
- PhysxBaseDeformableBodyAPI present: `False`.
- Initial runtime gap N01/N02/N03/N04: `None`, `None`, `None`, `None` mm.
- Fixed/dynamic node count: `None` / `None`.
- N01 static stability passed: `False`.
- N02 actual plate displacement: `None` mm; full pass-through `None`.
- N02 contact candidates: gap `None`, velocity `None`, relative deformation `None`.
- N03 ran: `False`; passed `False`; failure class `None`.
- N03 max thickness reduction: `None` mm; max relative deformation `None` mm; max penetration `None` mm.
- N04 ran: `False`; passed `False`.
- N04 plate total displacement: `None` mm; max thickness reduction `None` mm.
- N04 max compression strain_y: `None`; max relative deformation `None` mm; max penetration `None` mm.
- Any full pass-through: `False`.
- Any Tet flip: `False`.
- Tracking error unloaded/loaded max: `0.01718504040840041` / `None` mm; additional loaded `None` mm.
- Recovery within initial thickness +/-0.05 mm: N03 `None`, N04 `None`.
- Last 0.1 s mean residual: N03 `None`, N04 `None` mm.
- Last 0.1 s oscillation amplitude: N03 `None`, N04 `None` mm.

## Supported Inferences
- N02 contact onset is reported as three candidates; only deformation and velocity changes support physical contact beyond geometric gap closure.
- Loaded tracking error is compared against the v5m G04 unloaded reference and is not treated as calibrated force.

## Not Calibrated
- `projected_joint_force`, `incoming_joint_wrench`, and `drive_effort` are uncalibrated_candidate_only.
