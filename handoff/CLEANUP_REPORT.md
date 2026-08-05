# Cleanup Report

1. 整理前项目大小: 590M
2. 整理后项目大小: 20M
3. 压缩包大小: see `/root/autodl-tmp/hybrid_finger_sim_handoff.tar.zst`
4. 保留文件数量: 534
5. 删除文件数量: 2321
6. 删除渲染图片数量: 1443
7. 删除视频数量: 4
8. 保留USD数量: 89
9. 保留脚本数量: 76
10. 保留实验目录: runtime_validation_v5c_placement, runtime_validation_v5d_state, runtime_validation_v5m, runtime_validation_v5e_exact_steps, runtime_validation_v5g_collision_registration, silicone_material_fit_corrected, silicone_material_fit_uncertainty, silicone_material_v1, single_finger_bend_torque, torque_protocol_design, torque_debug_file_manifest, runtime_validation_v5h_official_coupon_rebuild, runtime_validation_v5i_material_damping, runtime_validation_v5l, unit_timing_v4
11. records_only目录: silicone_material_v1_tests, single_finger_bend_torque_with_silicone, rigid_finger_bend_render, rigid_finger_bend_render_from_golden, rigid_finger_theta2_plus10_render, static_joint_plus20_render, ball_indentation, bending_torque_with_silicone_surrogate_v1, bending_with_silicone_real_torque_v1, bending_with_silicone_v1, cad_overlap_check_updated, contact_exploration, contact_torque_v3, rigid_bending_sim_v1, rigid_bending_torque_v1, runtime_validation_v5, runtime_validation_v5b, runtime_validation_v5f_impact, runtime_validation_v5j, runtime_validation_v5k, runtime_validation_v5n, silicone_material_fit
12. 已验证可运行的入口脚本: `scripts/validate_exact_physics_steps_v5e.py`, `scripts/rebuild_custom_coupon_official_v5h.py`, `scripts/validate_minimal_prismatic_drive_v5m.py --case G03`; rigid theta2 retained as readable fallback records/USD, full entry currently known-limited.
13. 仍存在的绝对路径: see `handoff/ABSOLUTE_PATH_AUDIT.md`; project executable scripts/configs have no old project absolute path.
14. 未解决的依赖: none found by USD dependency audit; rigid theta2 Articulation runtime discovery remains a known script limitation.
15. 压缩包路径: /root/autodl-tmp/hybrid_finger_sim_handoff.tar.zst
16. SHA256: see `/root/autodl-tmp/hybrid_finger_sim_handoff.tar.zst.sha256`
17. 是否成功替换原results: yes
18. 是否已删除隔离目录: yes
19. 最终tree -L 3: see `handoff/final_tree_L3.txt`
20. 最终状态: SUCCESS

## Remaining Old-Path References

```text
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/final_summary.json:35:      "source_layer": "/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_case.usd"
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/final_summary.json:55:      "source_layer": "/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_small_velocity_case.usd"
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/final_summary.json:97:      "source_layer": "/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_case.usd"
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/final_summary.json:117:      "source_layer": "/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_small_velocity_case.usd"
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/final_summary.json:159:      "source_layer": "/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_case.usd"
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/final_summary.json:179:      "source_layer": "/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_small_velocity_case.usd"
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/final_summary.json:221:      "source_layer": "/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_case.usd"
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/final_summary.json:241:      "source_layer": "/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_small_velocity_case.usd"
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/final_summary.json:273:      "source_layer": "/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_current_damping_case.usd"
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/final_summary.json:293:      "source_layer": "/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_case.usd"
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/final_summary.json:313:      "source_layer": "/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_small_velocity_case.usd"
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/final_summary.json:325:  "final_report": "/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/final_report.md"
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/damping_readback.json:180:    "source_layer": "/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_current_damping_case.usd"
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/damping_readback.json:270:    "source_layer": "/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_case.usd"
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/damping_readback.json:290:    "source_layer": "/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_case.usd"
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/damping_readback.json:310:    "source_layer": "/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_case.usd"
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/damping_readback.json:330:    "source_layer": "/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_case.usd"
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/damping_readback.json:370:    "source_layer": "/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_case.usd"
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/damping_readback.json:390:    "source_layer": "/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_case.usd"
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/damping_readback.json:410:    "source_layer": "/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_case.usd"
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/damping_readback.json:440:    "source_layer": "/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_case.usd"
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/damping_readback.json:530:    "source_layer": "/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_small_velocity_case.usd"
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/damping_readback.json:550:    "source_layer": "/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_small_velocity_case.usd"
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/damping_readback.json:570:    "source_layer": "/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_small_velocity_case.usd"
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/damping_readback.json:590:    "source_layer": "/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_small_velocity_case.usd"
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/damping_readback.json:630:    "source_layer": "/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_small_velocity_case.usd"
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/damping_readback.json:650:    "source_layer": "/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_small_velocity_case.usd"
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/damping_readback.json:670:    "source_layer": "/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_small_velocity_case.usd"
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/damping_readback.json:700:    "source_layer": "/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_small_velocity_case.usd"
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/damping_readback.csv:19:current_damping_case,physxDeformableMaterial:elasticityDamping,/World/Materials/Ecoflex_v5e,True,0.10000000149011612,,0.10000000149011612,/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_current_damping_case.usd
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/damping_readback.csv:28:zero_damping_case,physxDeformableBody:linearDamping,/World/Coupon,True,0.0,,0.0,/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_case.usd
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/damping_readback.csv:30:zero_damping_case,physxDeformableBody:settlingDamping,/World/Coupon,True,0.0,,0.0,/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_case.usd
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/damping_readback.csv:32:zero_damping_case,physxDeformableBody:settlingThreshold,/World/Coupon,True,0.0,,0.0,/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_case.usd
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/damping_readback.csv:34:zero_damping_case,physxDeformableBody:sleepThreshold,/World/Coupon,True,0.0,,0.0,/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_case.usd
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/damping_readback.csv:38:zero_damping_case,physxDeformableBody:disableGravity,/World/Coupon,True,True,,True,/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_case.usd
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/damping_readback.csv:40:zero_damping_case,omniphysics:startsAsleep,/World/Coupon,True,False,,False,/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_case.usd
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/damping_readback.csv:42:zero_damping_case,omniphysics:kinematicEnabled,/World/Coupon,True,False,,False,/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_case.usd
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/damping_readback.csv:45:zero_damping_case,physxDeformableMaterial:elasticityDamping,/World/Materials/Ecoflex_v5e,True,0.0,,0.0,/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_case.usd
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/damping_readback.csv:54:zero_damping_small_velocity_case,physxDeformableBody:linearDamping,/World/Coupon,True,0.0,,0.0,/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_small_velocity_case.usd
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/damping_readback.csv:56:zero_damping_small_velocity_case,physxDeformableBody:settlingDamping,/World/Coupon,True,0.0,,0.0,/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_small_velocity_case.usd
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/damping_readback.csv:58:zero_damping_small_velocity_case,physxDeformableBody:settlingThreshold,/World/Coupon,True,0.0,,0.0,/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_small_velocity_case.usd
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/damping_readback.csv:60:zero_damping_small_velocity_case,physxDeformableBody:sleepThreshold,/World/Coupon,True,0.0,,0.0,/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_small_velocity_case.usd
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/damping_readback.csv:64:zero_damping_small_velocity_case,physxDeformableBody:disableGravity,/World/Coupon,True,True,,True,/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_small_velocity_case.usd
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/damping_readback.csv:66:zero_damping_small_velocity_case,omniphysics:startsAsleep,/World/Coupon,True,False,,False,/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_small_velocity_case.usd
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/damping_readback.csv:68:zero_damping_small_velocity_case,omniphysics:kinematicEnabled,/World/Coupon,True,False,,False,/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_small_velocity_case.usd
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5e_exact_steps/damping_readback.csv:71:zero_damping_small_velocity_case,physxDeformableMaterial:elasticityDamping,/World/Materials/Ecoflex_v5e,True,0.0,,0.0,/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_v5e_zero_damping_small_velocity_case.usd
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5h_official_coupon_rebuild/H00_official_rebuilt_custom_coupon/summary.json:3:  "usd": "/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_plate_v5h_H00_official_rebuilt_custom_coupon.usd",
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5h_official_coupon_rebuild/final_summary.json:70:      "usd": "/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_plate_v5g_C00_official_deformable_official_plate.usd"
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5h_official_coupon_rebuild/final_summary.json:139:      "usd": "/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_plate_v5g_C10_custom_coupon_official_plate.usd"
/root/autodl-tmp/hybrid_finger_sim/results/runtime_validation_v5h_official_coupon_rebuild/final_summary.json:143:    "usd": "/root/autodl-tmp/hybrid_finger_sim/assets/hybrid_finger/usd/coupon_plate_v5h_H00_official_rebuilt_custom_coupon.usd",
```
