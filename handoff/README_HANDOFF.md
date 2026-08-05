# Hybrid Finger Sim Handoff

1. Project uses Isaac Sim 6.0.1.
2. Stages use millimeter units: `metersPerUnit=0.001`.
3. Exact physics step is `dt=0.002 s`.
4. Recommended stepping call: `SimulationManager.step(steps=1)`.
5. Validated independent modules include: units and time step; deformable node state; H00 official coupon creation; minimal rigid-deformable collision; Young modulus trend; Prismatic Joint Drive; pure rigid theta2 numeric bend.
6. Not completed: correct full silicone encapsulation; stable soft-rigid coupling; trustworthy silicone torque; correct real rendering in the same physics run; independent torque API calibration.
7. `single_finger_bend_torque_with_silicone` is invalid.
8. Old approximately `29.75 N*m` result is invalid.
9. `PhysxBaseDeformableBodyAPI` breaks collision registration in the current H00 contact model.
10. Do not treat the corrected visual gate as a physics result.

Use `HYBRID_FINGER_SIM_ROOT` to override project root after moving the directory. Keep Isaac Sim, CUDA, drivers, and conda environments installed externally; only environment manifests are included here.
