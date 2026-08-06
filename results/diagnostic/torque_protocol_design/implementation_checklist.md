# Torque Protocol Implementation Checklist

## Scope of This Round

Completed design-only artifacts. No full-finger bending, no -30 deg formal torque experiment, and no torque CSV generation were run.

## Created Files

- `docs/torque_measurement_protocol.md`
- `configs/torque_measurement_protocol.yaml`
- `configs/torque_logging_fields.yaml`

## Existing Reusable Interfaces Found

### Angle and Velocity Readback

- `scripts/experiments/run_bending_with_silicone_real_torque_v1.py`
  - `art.get_dof_positions()`
  - `art.get_dof_velocities()`
  - `art.dof_names`
- `scripts/experiments/run_bending_contact_torque_v3.py`
  - `read_articulation(art)` returns DOF position and velocity arrays.
  - Saves `theta2_dof_name` and `theta2_dof_index` in drive readback.

### Torque and Effort Readback

- `scripts/experiments/run_bending_with_silicone_real_torque_v1.py`
  - `art.get_dof_projected_joint_forces()`
  - `art.get_dof_efforts()`
- `scripts/experiments/run_bending_contact_torque_v3.py`
  - `art.get_dof_projected_joint_forces()`
  - `art.get_dof_efforts()`
  - optional `art.get_measured_joint_forces()` with torque-vector projection for theta2.
- `scripts/experiments/run_joint_torque_calibration_v5.py`
  - `Articulation.get_dof_projected_joint_forces()`
  - `Articulation.get_link_incoming_joint_force()`
  - `EffortSensor`
  - `JointStateSensor` position and velocity readback.

### Exact-Step Timing Pattern

- `scripts/experiments/run_minimal_coupon_plate_impact_v5f.py`
  - uses `SimulationManager.register_callback(..., event=SimulationEvent.PHYSICS_POST_STEP)`
  - uses `SimulationManager.step(steps=1, update_fabric=False)`
  - logs callback count and simulation time.
- `scripts/validation/audit_deformable_collision_registration_v5g.py`
  - uses the same exact-step and callback validation pattern.

## Required Refactors Before Formal Torque Runs

- Replace formal experiment stepping based on `app.update()` with exact `SimulationManager.step(steps=1)`.
- Add `PHYSICS_POST_STEP` validation proving one step equals one callback and 0.002 s simulation-time increase.
- Save complete DOF name/index mappings with every formal run.
- Add acceleration fields for theta1/theta2/theta3 using exact-step finite differences or a validated sensor.
- Add drive readback fields for all three joints on every logged row or in synchronized metadata.
- Add silicone node speed, gap, penetration, and attachment-error logging.
- Add trajectory phase labels for all dynamic and quasi-static rows.
- Add steady-state window detection using velocity, acceleration, torque standard deviation, contact stability, and silicone node speed.
- Add R0/R1/R2/R3 case configuration and enforce identical trajectory, drive, rigid mass, inertia, solver, dt, and sampling.
- Implement matched-actual-angle or strictly synchronized subtraction for silicone incremental torque.
- Implement loading and unloading loop separation.

## Torque API Calibration Status

Available but not yet selected as formal primary channel:

- `Articulation.get_dof_projected_joint_forces()`
- incoming joint torque projection from measured/incoming joint wrench APIs
- `EffortSensor`
- `JointStateSensor` effort if available in the installed Isaac Sim sensor API

Calibration must still confirm unit, sign, DOF mapping, joint-axis direction, steady-state reading, dynamic reading, and API differences in a gravity-off single-DOF system with known applied force or torque.

## Formal Experiment Gates Still Missing

- Official custom coupon rebuild.
- Coupon versus simple Box real collision.
- No full penetration.
- Ecoflex material validation.
- `settlingDamping` usage clarification.
- Simplified single-joint soft-hard coupling validation.
- Root attachment validation.
- Part1 contact validation.
- Full-finger small-angle bending validation.
- Independent torque API calibration.
- Rigid-body mass and inertia source documentation.
- Exact physics-step timing for all formal data.

## Legacy 29.75 N m Peak

The old approximately 29.75 N m startup peak remains invalid. It must not be reused, relabeled, subtracted as a baseline, or interpreted as silicone resistance.

## Next Work After This Design Round

Continue the current custom coupon collision repair sequence:

1. Rebuild the custom coupon using the official deformable authoring path.
2. Verify coupon versus simple Box collision.
3. Validate Ecoflex material and damping behavior.
4. Run simplified single-joint soft-hard coupling.
5. Only then prepare complete finger torque experiments.

