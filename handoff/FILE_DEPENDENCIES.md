# File Dependencies

Entrypoint dependency summary. USD dependency details are in `USD_DEPENDENCIES.json`.

- `exact step test`: script `scripts/validate_exact_physics_steps_v5e.py`, USD `assets/hybrid_finger/usd/coupon_v5e_*.usd`, configs `none`, output `results/runtime_validation_v5e_exact_steps`.
- `H00 official coupon`: script `scripts/rebuild_custom_coupon_official_v5h.py`, USD `assets/hybrid_finger/usd/coupon_plate_v5h_H00_official_rebuilt_custom_coupon.usd`, configs `none`, output `results/runtime_validation_v5h_official_coupon_rebuild`.
- `collision registration matrix`: script `scripts/audit_deformable_collision_registration_v5g.py`, USD `assets/hybrid_finger/usd/coupon_plate_v5g_C00/C01/C10/C11*.usd`, configs `none`, output `results/runtime_validation_v5g_collision_registration`.
- `material stiffness/damping`: script `scripts/validate_ecoflex_material_damping_v5i.py`, USD `assets/hybrid_finger/usd/coupon_v5i_*.usd`, configs `configs/ecoflex0010_material_v1.yaml`, output `results/runtime_validation_v5i_material_damping`.
- `damping/contact compatibility`: script `scripts/validate_damping_collision_and_prismatic_plate_v5l.py`, USD `assets/hybrid_finger/usd/coupon_v5l_*.usd`, configs `none`, output `results/runtime_validation_v5l`.
- `G00-G04 prismatic drive`: script `scripts/validate_minimal_prismatic_drive_v5m.py`, USD `assets/hybrid_finger/usd/prismatic_v5m_*.usd`, configs `none`, output `results/runtime_validation_v5m`.
- `rigid single finger bend`: script `scripts/run_single_finger_bend_torque.py`, USD `results/single_finger_bend_torque/single_finger_bend_torque_scene_rigid_fallback.usd`, configs `assets/hybrid_finger/usd/soft_hard_bending_with_silicone_real_torque_v1.usd`, output `results/single_finger_bend_torque`.
