# Contact Torque v3 Final Report

## Current Gate Status

Stopped at the unit audit gate. No contact experiment, torque comparison, or formal rendering was run after this failure.

## Unit Findings

1. Original Stage unit setting: `metersPerUnit = 0.001`, `upAxis = Y`.
2. `kilogramsPerUnit` read back as `1.0`, but it is not explicitly authored on the stage.
3. Physics scene `timeStepsPerSecond` read back as `60`, not the requested `500` for `physics_dt = 0.002 s`.
4. Authored Ecoflex `youngsModulus = 55000` converts to approximately `5.5e7 Pa` under the local PhysX deformable stage-unit convention, which is `1000x` the claimed `55000 Pa`.
5. Authored Ecoflex `density = 1040` converts to approximately `1.04e12 kg/m^3`, which is `1e9x` the claimed `1040 kg/m^3`.
6. Authored rigid diagonal inertia `0.001` converts to approximately `1e-9 kg*m^2` with `metersPerUnit = 0.001` and `kilogramsPerUnit = 1`.
7. Current `contactOffset = 0.0001` stage units converts to `0.0001 mm`, or about `0.1 um`.
8. `deformableUtils.add_deformable_material` in the installed `omni.physx` source uses the default Young's modulus conversion pattern `SI * metersPerUnit / kilogramsPerUnit`; it does not automatically convert explicitly supplied user values.

## Stop Reason

The stop condition is met: the SI interpretation of the authored Young's modulus differs from `55000 Pa` by more than `10x`. The density discrepancy is even larger. Continuing into contact, attachment, or force interpretation would mix unit errors with solver/contact effects.

## Files Generated

- `results/contact_torque_v3/unit_audit/raw_usd_values.json`
- `results/contact_torque_v3/unit_audit/converted_si_values.json`
- `results/contact_torque_v3/unit_audit/unit_consistency_report.md`
- `assets/hybrid_finger/usd/contact_torque_v3_unit_audit_source.usd`

## Pending Gates

- Build and test `U1_mm_stage_corrected` with authored `kilogramsPerUnit`, stage-unit material conversion, corrected inertia, and contact distances.
- Build and test `U2_si_stage` with geometry scaled to meters.
- Only after a corrected unit route passes should `physics_dt`, collider, overlap, attachment filtering, raw contact impulse, baseline torque, and rendering gates proceed.
