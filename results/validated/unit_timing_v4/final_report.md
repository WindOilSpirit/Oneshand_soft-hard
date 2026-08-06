# Unit Timing v4 Report

## Status

Old theta2/contact torque results are marked `invalid_for_physical_interpretation_due_to_unit_and_timestep_mismatch` in `old_results_invalid_for_physical_interpretation.txt`. No old result files were deleted or edited.

No contact scan, attachment scan, fixed ping-pong ball run, theta2 physical torque interpretation, or formal -30 degree render was run in this round.

## U1 mm corrected

- USD: `assets/hybrid_finger/usd/soft_hard_u1_mm_corrected_v4.usd`
- metersPerUnit: `0.001`
- kilogramsPerUnit: `1.0`, explicitly authored
- timeStepsPerSecond: `500`
- authored Ecoflex density: `1.04e-6` stage_mass/stage_length^3
- authored Ecoflex Young's modulus: `55.0` stage pressure units
- authored gravity: `9810` stage_length/s^2
- converted density: `1040.000029 kg/m^3`
- converted Young's modulus: `55000 Pa`
- converted gravity: `9.81 m/s^2`

Rigid mass/inertia SI readback is in `u1_mm/rigid_mass_inertia.csv`. Each link keeps the target mass; explicit inertia is authored as `1000 kg*mm^2`, converting to `0.001 kg*m^2` for each diagonal component.

Drive SI interpretation is in `u1_mm/drive_conversion.csv`. For theta1/theta2/theta3, raw angular stiffness `2,000,000` corresponds to `2.0 N*m/rad`, raw damping `200,000` corresponds to `0.2 N*m*s/rad`, and raw `maxForce=100,000,000` corresponds to `100 N*m` if interpreted as stage torque.

## U2 coupon

- U1 coupon USD: `assets/hybrid_finger/usd/u1_mm_coupon_v4.usd`
- U2 coupon USD: `assets/hybrid_finger/usd/u2_si_coupon_v4.usd`
- Physical size: `0.03 x 0.01 x 0.01 m`
- Shared topology: `8` nodes, `5` tets
- U1 coupon: density `1.04e-6`, Young's modulus `55`, gravity `9810`
- U2 coupon: density `1040`, Young's modulus `55000`, gravity `9.81`
- No parent Xform scale is used.

## U1/U2 validation

- T0 geometry volume: U1 `3.000000000000001e-06 m^3`, U2 `2.999999798834331e-06 m^3`, relative error `6.7055e-08`, passed.
- T1 expected mass: U1 `0.0031200000000000012 kg`, U2 `0.003119999790787704 kg`, relative error `6.7055e-08`, passed.
- T2 gravity reaction: `unavailable`; no runtime deformable force readback implemented, no fabricated reaction.
- T3 displacement reaction: `unavailable`; no runtime force-displacement curve implemented.
- T4 recovery: `unavailable`; no runtime deformable node validation implemented.

Because T2/T3/T4 are unavailable, U1/U2 material validation is incomplete and the gate to full hand experiments is not passed.

## Timing validation

- requested_dt: `0.002`
- runtime_dt: `0.002`
- timeStepsPerSecond: `500.0`
- timeline_timeCodesPerSecond: `500`
- velocity integration relative error: `0.0`
- status: `passed`

This timing check used a clean SimulationApp child process and analytical trajectory integration. It did not run the full theta2 articulation.

## Torque calibration

Projected torque unit calibration was not run. It is intentionally deferred because U1/U2 runtime reaction/displacement validation is incomplete. Outputs are present under `torque_calibration/` with `not_run` status.

## part3 Mesh/Mesh_1

`part3/Mesh` and `part3/Mesh_1` are not byte-identical by world-geometry hash. Their AABBs overlap fully relative to the smaller AABB, but this audit cannot prove duplicate solid collider volume because surface volume is not trusted. In U1 no CollisionAPI is enabled for either mesh, so there is no duplicate active part3 collider in the corrected no-contact baseline.

## Contact/Attachment Qualification

Current status: not qualified to enter contact or attachment experiments. Required blockers remaining:

- U1/U2 runtime gravity reaction validation is unavailable.
- U1/U2 runtime displacement reaction validation is unavailable.
- projected torque unit calibration has not been run.
- part3 overlap needs a stronger solid/proxy-level interpretation before enabling part3 contact.
