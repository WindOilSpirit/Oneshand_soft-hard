# Runtime Validation v5

## Gate Status

- Overall status: failed gate, not qualified for contact/attachment/full finger experiments.
- Full finger silicone contact, deformable attachment, fixed ping-pong, formal theta2 -30 degree bending, and formal rendering were not run.
- U1 coupon Volume Deformable API creation returned true, but the runtime test produced no coupon-bottom_plate contact and zero support force.
- U1 coupon cooking reported one inverted tet out of five; the TetMesh orientation must be fixed before this coupon can be used as a material validation artifact.
- Deformable nodal position/velocity readback was unavailable on the current CPU tensor view: `CpuSimulationView::getSimulationNodalPositions is not implemented yet`.

## Required Answers

1. ContactSensor.force unit: unavailable. The gravity support test did not generate valid contact force, so units cannot be inferred.
2. raw impulse/dt versus sensor force: unavailable. No valid raw contacts were recorded.
3. U1/U2 support force near m*g: failed before U2. U1 stable mean force was `0.0` versus expected `0.0306072 N`.
4. U1/U2 compression curve consistency: not run due gravity gate failure.
5. Recovery consistency: not run due gravity gate failure.
6. Full articulation dt and velocity integration: not run due material gate failure.
7. projected joint force unit: not confirmed.
8. EffortSensor and incoming joint torque consistency: not confirmed. The independent pendulum was not recognized as an articulation at `/World/Pendulum`.
9. API suitable for formal theta2 torque: none selected yet.
10. Hardware mass/inertia physical reasonableness: not confirmed. Meshes are not watertight, so volume-based mass estimates are unavailable; SolidWorks mass properties are required.
11. Qualification for root attachment and part1 contact: no.
