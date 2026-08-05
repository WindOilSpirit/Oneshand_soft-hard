# Torque Measurement Protocol

## 1. Purpose

This protocol defines the formal joint-torque measurement design for the Isaac Sim 6.0.1 soft-hard hybrid finger project.

The final research question is how the required joint drive torque changes as the silicone-covered finger bends from 0 deg to -30 deg, as a function of time, actual angle, velocity, acceleration, and silicone contact state.

The formal experiment must report:

- dynamic total torque;
- quasi-static holding torque at selected angles;
- silicone incremental torque relative to a pure rigid baseline;
- loading and unloading torque loops.

The experiment must not report only one maximum torque value.

## 2. Current Prerequisite Gates

Formal full-finger -30 deg torque experiments are blocked until every gate below has passed:

1. Rebuild the custom coupon using the official deformable authoring path.
2. Verify real collision between the coupon and a simple Box.
3. Verify that full penetration no longer occurs.
4. Restore Ecoflex material parameters and pass basic validation.
5. Clarify the correct use and effect of `settlingDamping`.
6. Pass a simplified single-joint soft-hard coupling test.
7. Pass root attachment validation.
8. Pass part1 contact validation.
9. Pass small-angle full-finger bending.
10. Complete independent torque API calibration.
11. Document rigid-body mass and inertia sources.
12. Use exact physics-step time for all recorded data.

If any gate is not passed, no formal -30 deg torque result may be generated or interpreted.

## 3. Physical Units

Formal experiments use:

- `metersPerUnit = 0.001`
- `kilogramsPerUnit = 1.0`
- `gravityMagnitude = 0`
- angle unit: radian in CSV and YAML, degree only for labels and target lists
- torque unit: N m, after API calibration confirms conversion and sign
- force unit: N
- distance unit in geometry readback: stage unit unless explicitly converted; reported gap, penetration, and attachment error should be in mm
- time unit: s

Every rigid body must set `disableGravity = true`.

Because gravity is off:

```text
tau_gravity = 0
```

This does not imply that measured torque is pure silicone torque.

## 4. Time-Step Requirements

Formal experiments use:

- `physics_dt = 0.002 s`
- physics frequency = 500 Hz

Each recorded row corresponds to exactly one physics step. The only accepted single-step interface is:

```python
SimulationManager.step(steps=1)
```

The following are not accepted as one 0.002 s physics step:

```python
app.update()
simulation_app.update()
```

Before formal experiments, a `PHYSICS_POST_STEP` callback must prove:

```text
one SimulationManager.step(steps=1)
= one physics callback
= simulation time increase of 0.002 s
```

The log must include callback count, physics step count, simulation time, and callback `dt`.

## 5. Torque Components

The measured joint torque is interpreted as:

```text
tau_measured =
    tau_inertia
  + tau_drive_and_joint_damping
  + tau_silicone_elastic
  + tau_contact
  + tau_attachment
  + tau_numerical
```

With gravity disabled:

```text
tau_gravity = 0
```

During bending, measured torque may still include rigid-link inertia, silicone inertia, drive action, joint damping, silicone elastic recovery, silicone-rigid contact, attachment constraints, and numerical startup transients. No instantaneous peak may be labeled as silicone resistance unless the baseline subtraction, phase labeling, API calibration, and quasi-static criteria support that interpretation.

## 6. Three Torque Experiments

### 6.1 Dynamic Total Torque

After all gates pass, run continuous bending:

```text
0 deg -> -30 deg -> hold -> 0 deg
```

The target trajectory must be smooth, preferably a quintic polynomial, and must include:

- smooth acceleration;
- middle motion;
- smooth deceleration;
- -30 deg hold;
- smooth return;
- 0 deg hold.

This experiment answers how much instantaneous torque the drive must carry during the specified motion. Dynamic peaks may include inertia and contact transients and must not be interpreted as static silicone resistance.

### 6.2 Quasi-Static Holding Torque

Move slowly to each target:

- -2 deg
- -5 deg
- -10 deg
- -20 deg
- -30 deg

After reaching each target, stop and hold until all steady-state criteria are continuously satisfied for the configured window.

Report each steady window using:

- `mean_torque`
- `std_torque`
- `median_torque`
- `min_torque`
- `max_torque`

Startup peaks are not quasi-static results.

### 6.3 Silicone Incremental Torque

Run strict control cases:

- `R0`: pure PLA rigid finger, no silicone, no deformable, same rigid bodies, joints, and drive parameters.
- `R1`: rigid finger plus silicone root attachment, no silicone-inner-skeleton contact or controlled collision filtering.
- `R2`: rigid finger plus root attachment plus part1 contact.
- `R3`: complete target silicone contact model.

All cases must share the same initial joint angles, target trajectory, velocity, acceleration, joint drive parameters, rigid-body masses, rigid-body inertias, physics dt, solver settings, and data sampling times.

Definitions:

```text
delta_tau_silicone = tau_with_silicone - tau_rigid_baseline
delta_tau_attachment = tau_R1 - tau_R0
delta_tau_part1_contact = tau_R2 - tau_R1
delta_tau_remaining_contact = tau_R3 - tau_R2
```

Differences may only be computed at the same actual angle or the same experiment phase. CSV row-number subtraction is allowed only when physics steps are strictly synchronized.

## 7. Control Experiments

Required controls:

- identical R0/R1/R2/R3 trajectory and drive settings;
- independent single-DOF torque API calibration with gravity off;
- exact-step timing validation;
- rigid-only baseline with documented mass and inertia;
- contact filtering readback for every silicone contact case.

The old approximately 29.75 N m startup peak is invalid and must not be reused.

## 8. Required Recorded Fields

Every physics step must record the fields defined in `configs/torque_logging_fields.yaml`, including:

- physics step and simulation time;
- target and actual joint angles for theta1, theta2, and theta3;
- joint velocities and accelerations;
- projected joint force channels;
- incoming joint wrench channels;
- effort sensor channels;
- drive readback values;
- silicone displacement and speed metrics;
- silicone-rigid gap and penetration metrics;
- attachment error metrics;
- contact case id;
- trajectory phase;
- steady-state flag;
- finite-value flag;
- DOF name and index mapping metadata.

Unlabeled numeric DOF indices are not accepted.

## 9. Steady-State Criteria

A quasi-static steady-state window is valid only when all conditions hold continuously for the configured duration:

```text
abs(joint_velocity) < velocity_threshold
abs(joint_acceleration) < acceleration_threshold
torque_std < torque_std_threshold
contact_state is stable
silicone_node_speed is below threshold
all_values_finite is true
```

The window must occur after target arrival and settling, not during the first motion frame.

## 10. Data Processing

Dynamic analysis:

- plot torque versus time;
- plot torque versus actual angle;
- label every peak by trajectory phase;
- report angular velocity and acceleration alongside torque.

Quasi-static analysis:

- identify valid steady windows;
- compute mean, standard deviation, median, min, and max torque;
- report target angle and actual-angle distribution for the same window.

Silicone incremental analysis:

- compare R1/R2/R3 against R0 at matched actual angle or synchronized phase;
- compute attachment, part1-contact, and remaining-contact increments;
- do not subtract unsynchronized CSV rows.

Loading-unloading loop analysis:

- separate loading `0 deg -> -30 deg` from unloading `-30 deg -> 0 deg`;
- plot torque versus actual angle for each path;
- state whether the material model supports true viscoelastic hysteresis.

## 11. Invalid Interpretations

Formal reports must not:

- call the first motion-frame peak silicone resistance;
- report only maximum torque;
- ignore target angle, actual angle, velocity, and acceleration;
- reinterpret the old 29.75 N m peak as valid;
- call dynamic total torque quasi-static silicone torque;
- call all loading-unloading differences real Ecoflex hysteresis if the material model does not implement true viscoelastic hysteresis;
- choose a torque API before independent calibration passes;
- generate placeholder torque CSV files or fabricated results.

## 12. Formal Experiment Pass Conditions

A formal torque experiment is valid only if:

1. all prerequisite gates are passed;
2. exact-step timing validation passes;
3. torque API calibration selects and documents the primary theta2 torque channel;
4. every row has finite required values or an explicit invalid flag;
5. DOF names and indices are saved;
6. loading and unloading phases are labeled separately;
7. R0/R1/R2/R3 controls are synchronized or compared by actual angle;
8. penetration and attachment errors stay within configured validity thresholds;
9. startup transients are labeled and excluded from quasi-static windows;
10. the report clearly distinguishes dynamic total torque, quasi-static holding torque, and silicone incremental torque.

