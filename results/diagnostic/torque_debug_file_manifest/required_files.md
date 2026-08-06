# Script Entrypoints

## exact step test

- Entry script: `scripts/validation/validate_exact_physics_steps_v5e.py`
- Input USD: `assets/hybrid_finger/usd/coupon_v5e_*.usd`
- Config files: `none`
- Output directory: `results/validated/runtime_validation_v5e_exact_steps`
- Python environment: Isaac Sim 6.0.1 conda env
- Validated status: VALIDATED_BASELINE
- Known limitations: No render; exact dt=0.002 s stepping/velocity-unit benchmark.

## H00 official coupon

- Entry script: `scripts/validation/rebuild_custom_coupon_official_v5h.py`
- Input USD: `assets/hybrid_finger/usd/coupon_plate_v5h_H00_official_rebuilt_custom_coupon.usd`
- Config files: `none`
- Output directory: `results/validated/runtime_validation_v5h_official_coupon_rebuild`
- Python environment: Isaac Sim 6.0.1 conda env
- Validated status: VALIDATED_BASELINE
- Known limitations: Current successful deformable coupon contact baseline.

## collision registration matrix

- Entry script: `scripts/validation/audit_deformable_collision_registration_v5g.py`
- Input USD: `assets/hybrid_finger/usd/coupon_plate_v5g_C00/C01/C10/C11*.usd`
- Config files: `none`
- Output directory: `results/validated/runtime_validation_v5g_collision_registration`
- Python environment: Isaac Sim 6.0.1 conda env
- Validated status: VALIDATED_BASELINE
- Known limitations: Minimal C00/C01/C10/C11 matrix retained; no render outputs.

## material stiffness/damping

- Entry script: `scripts/validation/validate_ecoflex_material_damping_v5i.py`
- Input USD: `assets/hybrid_finger/usd/coupon_v5i_*.usd`
- Config files: `configs/ecoflex0010_material_v1.yaml`
- Output directory: `results/diagnostic/runtime_validation_v5i_material_damping`
- Python environment: Isaac Sim 6.0.1 conda env
- Validated status: PARTIAL_OR_DIAGNOSTIC
- Known limitations: Young modulus trend validated; elasticity damping not proven; slow compression incomplete.

## damping/contact compatibility

- Entry script: `scripts/validation/validate_damping_collision_and_prismatic_plate_v5l.py`
- Input USD: `assets/hybrid_finger/usd/coupon_v5l_*.usd`
- Config files: `none`
- Output directory: `results/diagnostic/runtime_validation_v5l`
- Python environment: Isaac Sim 6.0.1 conda env
- Validated status: PARTIAL_OR_DIAGNOSTIC
- Known limitations: PhysxBaseDeformableBodyAPI breaks current H00 collision registration.

## G00-G04 prismatic drive

- Entry script: `scripts/validation/validate_minimal_prismatic_drive_v5m.py`
- Input USD: `assets/hybrid_finger/usd/prismatic_v5m_*.usd`
- Config files: `none`
- Output directory: `results/validated/runtime_validation_v5m`
- Python environment: Isaac Sim 6.0.1 conda env
- Validated status: VALIDATED_BASELINE
- Known limitations: Prismatic Joint Drive success baseline; no deformable coupon.

## rigid single finger bend

- Entry script: `scripts/experiments/run_single_finger_bend_torque.py`
- Input USD: `results/validated/single_finger_bend_torque/single_finger_bend_torque_scene_rigid_fallback.usd`
- Config files: `assets/hybrid_finger/usd/soft_hard_bending_with_silicone_real_torque_v1.usd`
- Output directory: `results/validated/single_finger_bend_torque`
- Python environment: Isaac Sim 6.0.1 conda env
- Validated status: PARTIAL_OR_DIAGNOSTIC
- Known limitations: Rigid fallback numeric experiment only; silicone physics/render invalid; torque API not independently calibrated.

