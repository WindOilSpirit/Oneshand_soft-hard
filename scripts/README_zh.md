# 中文说明：scripts

脚本入口目录，包含构建、审计、验证、拟合和历史渲染脚本。

运行脚本前先进入项目根目录，并设置 HYBRID_FINGER_SIM_ROOT。优先运行 validate_exact_physics_steps_v5e.py、rebuild_custom_coupon_official_v5h.py 和 validate_minimal_prismatic_drive_v5m.py --case G03 作为 smoke test。

## 操作方法

- 先从项目根目录运行脚本，不要在 `scripts/` 子目录内直接运行相对路径敏感的脚本。
- 设置 `HYBRID_FINGER_SIM_ROOT` 指向项目根目录；迁移到新机器后尤其需要检查该变量。
- 首次验证优先运行 `validate_exact_physics_steps_v5e.py`、`rebuild_custom_coupon_official_v5h.py` 和 `validate_minimal_prismatic_drive_v5m.py --case G03`。
- 历史渲染、视频、完整硅胶弯曲和参数扫描脚本不要作为首个验证入口；如需重跑，应输出到新目录并保留 JSON/CSV/MD 记录。

## 文件说明

### `analyze_bending_torque_with_silicone_surrogate_v1.py`

Python 辅助脚本；从项目根目录运行，并使用 HYBRID_FINGER_SIM_ROOT 指向项目根。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `analyze_rigid_bending_torque_v1.py`

Python 辅助脚本；从项目根目录运行，并使用 HYBRID_FINGER_SIM_ROOT 指向项目根。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `apply_silicone_material_v1.py`

构建/转换/修复脚本，会生成或修改 USD/结果；运行前确认输出目录和备份策略。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `audit_attachment_filtering_v3.py`

审计脚本，用于检查单位、拓扑、碰撞、质量或依赖状态。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `audit_collider_geometry_v3.py`

审计脚本，用于检查单位、拓扑、碰撞、质量或依赖状态。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `audit_contact_exploration_versions.py`

审计脚本，用于检查单位、拓扑、碰撞、质量或依赖状态。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `audit_deformable_collision_registration_v5g.py`

审计脚本，用于检查单位、拓扑、碰撞、质量或依赖状态。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `audit_deformable_topology.py`

审计脚本，用于检查单位、拓扑、碰撞、质量或依赖状态。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `audit_dimensionful_properties_v4.py`

审计脚本，用于检查单位、拓扑、碰撞、质量或依赖状态。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `audit_initial_silicone_hardware_overlap.py`

审计脚本，用于检查单位、拓扑、碰撞、质量或依赖状态。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `audit_low_strain_uncertainty.py`

审计脚本，用于检查单位、拓扑、碰撞、质量或依赖状态。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `audit_physics_units_v3.py`

审计脚本，用于检查单位、拓扑、碰撞、质量或依赖状态。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `audit_pla_mass_properties_v5b.py`

审计脚本，用于检查单位、拓扑、碰撞、质量或依赖状态。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `audit_rigid_bending_baseline_v1.py`

审计脚本，用于检查单位、拓扑、碰撞、质量或依赖状态。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `audit_rigid_mass_properties_v5.py`

审计脚本，用于检查单位、拓扑、碰撞、质量或依赖状态。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `build_pla_rigid_properties_v5b.py`

构建/转换/修复脚本，会生成或修改 USD/结果；运行前确认输出目录和备份策略。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `build_u1_mm_corrected_v4.py`

构建/转换/修复脚本，会生成或修改 USD/结果；运行前确认输出目录和备份策略。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `build_u2_si_coupon_v4.py`

构建/转换/修复脚本，会生成或修改 USD/结果；运行前确认输出目录和备份策略。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `calibrate_coupon_runtime_state_v5d.py`

Python 辅助脚本；从项目根目录运行，并使用 HYBRID_FINGER_SIM_ROOT 指向项目根。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `calibrate_silicone_ball_indentation.py`

Python 辅助脚本；从项目根目录运行，并使用 HYBRID_FINGER_SIM_ROOT 指向项目根。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `check_updated_cad_overlap.py`

Python 辅助脚本；从项目根目录运行，并使用 HYBRID_FINGER_SIM_ROOT 指向项目根。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `contact_exploration_utils.py`

Python 辅助脚本；从项目根目录运行，并使用 HYBRID_FINGER_SIM_ROOT 指向项目根。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `convert_soft_hard_cad.py`

构建/转换/修复脚本，会生成或修改 USD/结果；运行前确认输出目录和备份策略。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `create_soft_hard_visual_usd.py`

构建/转换/修复脚本，会生成或修改 USD/结果；运行前确认输出目录和备份策略。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `extract_silicone_influenced_drive_torque_v1.py`

Python 辅助脚本；从项目根目录运行，并使用 HYBRID_FINGER_SIM_ROOT 指向项目根。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `fit_ecoflex0010_corrected.py`

材料或曲线拟合脚本；当前结果已保留，不建议无目的重跑。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `fit_hyperelastic_to_physx.py`

材料或曲线拟合脚本；当前结果已保留，不建议无目的重跑。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `fit_indentation_E.py`

材料或曲线拟合脚本；当前结果已保留，不建议无目的重跑。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `fix_coupon_plate_placement_v5c.py`

构建/转换/修复脚本，会生成或修改 USD/结果；运行前确认输出目录和备份策略。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `plot_and_render_selected_h00_with_pingpong.py`

渲染/绘图历史脚本；当前交接原则下不要优先运行，避免生成大量图片或视频。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `plot_contact_torque_v3.py`

渲染/绘图历史脚本；当前交接原则下不要优先运行，避免生成大量图片或视频。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `plot_runtime_validation_v5.py`

渲染/绘图历史脚本；当前交接原则下不要优先运行，避免生成大量图片或视频。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `plot_u1_u2_validation_v4.py`

渲染/绘图历史脚本；当前交接原则下不要优先运行，避免生成大量图片或视频。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `rebuild_custom_coupon_official_v5h.py`

构建/转换/修复脚本，会生成或修改 USD/结果；运行前确认输出目录和备份策略。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `render_coupon_impact_v5b_attempt3_stride10.py`

渲染/绘图历史脚本；当前交接原则下不要优先运行，避免生成大量图片或视频。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `render_initial_state_with_pingpong.py`

渲染/绘图历史脚本；当前交接原则下不要优先运行，避免生成大量图片或视频。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `render_single_finger_bend_torque_with_silicone_frames.py`

渲染/绘图历史脚本；当前交接原则下不要优先运行，避免生成大量图片或视频。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `render_single_finger_formal_result_gate_frames.py`

渲染/绘图历史脚本；当前交接原则下不要优先运行，避免生成大量图片或视频。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `render_single_finger_initial_hold_corrected_visual_frames.py`

渲染/绘图历史脚本；当前交接原则下不要优先运行，避免生成大量图片或视频。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `render_single_finger_initial_hold_with_silicone_frames.py`

渲染/绘图历史脚本；当前交接原则下不要优先运行，避免生成大量图片或视频。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `render_single_finger_silicone_gate_frames.py`

渲染/绘图历史脚本；当前交接原则下不要优先运行，避免生成大量图片或视频。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `render_soft_hard_bending_videos.py`

渲染/绘图历史脚本；当前交接原则下不要优先运行，避免生成大量图片或视频。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `render_soft_hard_visual.py`

渲染/绘图历史脚本；当前交接原则下不要优先运行，避免生成大量图片或视频。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `render_static_joint_plus20.py`

渲染/绘图历史脚本；当前交接原则下不要优先运行，避免生成大量图片或视频。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `render_theta2_30deg_corrected_sparse_frames.py`

渲染/绘图历史脚本；当前交接原则下不要优先运行，避免生成大量图片或视频。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `repair_and_impact_coupon_v5b.py`

构建/转换/修复脚本，会生成或修改 USD/结果；运行前确认输出目录和备份策略。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `run_bending_contact_torque_v3.py`

运行脚本，用于执行具体仿真或历史实验；运行前先阅读对应结果目录说明。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `run_bending_with_silicone_real_torque_v1.py`

运行脚本，用于执行具体仿真或历史实验；运行前先阅读对应结果目录说明。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `run_collision_filter_scan.py`

运行脚本，用于执行具体仿真或历史实验；运行前先阅读对应结果目录说明。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `run_contact_mode_sweep_theta2_30deg.py`

运行脚本，用于执行具体仿真或历史实验；运行前先阅读对应结果目录说明。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `run_contact_offset_scan.py`

运行脚本，用于执行具体仿真或历史实验；运行前先阅读对应结果目录说明。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `run_coupon_runtime_validation_v5.py`

运行脚本，用于执行具体仿真或历史实验；运行前先阅读对应结果目录说明。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `run_hybrid_scan.py`

运行脚本，用于执行具体仿真或历史实验；运行前先阅读对应结果目录说明。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `run_joint_torque_calibration_v5.py`

运行脚本，用于执行具体仿真或历史实验；运行前先阅读对应结果目录说明。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `run_kinematic_diagnostic.py`

运行脚本，用于执行具体仿真或历史实验；运行前先阅读对应结果目录说明。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `run_minimal_coupon_plate_impact_v5f.py`

运行脚本，用于执行具体仿真或历史实验；运行前先阅读对应结果目录说明。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `run_part2_collider_scan.py`

运行脚本，用于执行具体仿真或历史实验；运行前先阅读对应结果目录说明。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `run_rigid_bending_sim_v1.py`

运行脚本，用于执行具体仿真或历史实验；运行前先阅读对应结果目录说明。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `run_rigid_deformable_contact_scan.py`

运行脚本，用于执行具体仿真或历史实验；运行前先阅读对应结果目录说明。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `run_rigid_finger_bend_render.py`

运行脚本，用于执行具体仿真或历史实验；运行前先阅读对应结果目录说明。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `run_rigid_finger_bend_render_from_golden.py`

运行脚本，用于执行具体仿真或历史实验；运行前先阅读对应结果目录说明。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `run_rigid_finger_theta2_plus10_render.py`

运行脚本，用于执行具体仿真或历史实验；运行前先阅读对应结果目录说明。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `run_root_attachment_scan.py`

运行脚本，用于执行具体仿真或历史实验；运行前先阅读对应结果目录说明。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `run_silicone_material_v1_tests.py`

运行脚本，用于执行具体仿真或历史实验；运行前先阅读对应结果目录说明。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `run_single_finger_bend_torque.py`

运行脚本，用于执行具体仿真或历史实验；运行前先阅读对应结果目录说明。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `run_single_finger_bend_torque_with_silicone.py`

运行脚本，用于执行具体仿真或历史实验；运行前先阅读对应结果目录说明。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `run_updated_cad_contact_static_smoke.py`

运行脚本，用于执行具体仿真或历史实验；运行前先阅读对应结果目录说明。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `summarize_contact_exploration.py`

Python 辅助脚本；从项目根目录运行，并使用 HYBRID_FINGER_SIM_ROOT 指向项目根。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `validate_damping_and_kinematic_plate_v5j.py`

验证脚本，用于复现实验基准或短测试；通常从项目根目录运行。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `validate_damping_collision_and_prismatic_plate_v5l.py`

验证脚本，用于复现实验基准或短测试；通常从项目根目录运行。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `validate_ecoflex_material_damping_v5i.py`

验证脚本，用于复现实验基准或短测试；通常从项目根目录运行。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `validate_exact_physics_steps_v5e.py`

验证脚本，用于复现实验基准或短测试；通常从项目根目录运行。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `validate_legacy_damping_and_kinematic_target_v5k.py`

验证脚本，用于复现实验基准或短测试；通常从项目根目录运行。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `validate_minimal_prismatic_drive_v5m.py`

验证脚本，用于复现实验基准或短测试；通常从项目根目录运行。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `validate_prismatic_plate_coupon_compression_v5n.py`

验证脚本，用于复现实验基准或短测试；通常从项目根目录运行。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `validate_units_timing_v4.py`

验证脚本，用于复现实验基准或短测试；通常从项目根目录运行。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。
