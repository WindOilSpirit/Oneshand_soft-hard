# Experiment Index

| 实验 | 目的 | 状态 | 备注 |
| - | - | - | - |
| `unit_timing_v4` | 验证毫米单位和 physics timestep | validated | 位于 `results/validated/unit_timing_v4` |
| `runtime_validation_v5e_exact_steps` | 验证 `SimulationManager.step(steps=1)` 与 `dt=0.002 s` | validated | 位于 `results/validated/runtime_validation_v5e_exact_steps` |
| `runtime_validation_v5g_collision_registration` | 验证刚体-可变形体碰撞注册矩阵 | validated | 位于 `results/validated/runtime_validation_v5g_collision_registration` |
| `runtime_validation_v5h_official_coupon_rebuild` | 验证官方方式创建 deformable coupon | validated | 当前最重要 deformable contact 基线 |
| `runtime_validation_v5m` | 验证 G00-G04 prismatic joint drive | validated | G03 是推荐迁移 smoke 基准 |
| `single_finger_bend_torque` | 单关节 theta2 弯曲数值测试 | validated diagnostic | rigid fallback，不是可靠 silicone 结果 |
| `runtime_validation_v5c_placement` | 坐标放置和读回诊断 | diagnostic | 位于 `results/diagnostic` |
| `runtime_validation_v5d_state` | deformable 节点状态和生命周期诊断 | diagnostic | 位于 `results/diagnostic` |
| `runtime_validation_v5f_impact` | coupon impact 历史诊断 | diagnostic | 不作为正式成功结果 |
| `runtime_validation_v5i_material_damping` | Ecoflex 材料刚度/阻尼诊断 | diagnostic | Young modulus 趋势可参考，阻尼未证明 |
| `runtime_validation_v5j` | damping 和 kinematic target 历史验证 | diagnostic | 不作为正式成功结果 |
| `runtime_validation_v5k` | legacy damping/kinematic target 诊断 | diagnostic | 不作为正式成功结果 |
| `runtime_validation_v5l` | damping/contact/prismatic plate 诊断 | diagnostic | 记录 `PhysxBaseDeformableBodyAPI` 与 H00 接触冲突 |
| `contact_exploration` | 接触模式早期探索 | historical | 结论混杂，仅用于追溯 |
| `contact_torque_v3` | 早期接触力矩探索 | historical | 不能作为正式 torque 结论 |
| `bending_with_silicone_real_torque_v1` | 早期带硅胶力矩测试 | historical | mixed history，不能作为可靠结果 |
| `single_finger_bend_torque_with_silicone` | 带硅胶力矩测试 | invalid | physical silicone render incorrect |
| `rigid_finger_theta2_plus10_render` | theta2 渲染尝试 | invalid | 历史失败渲染 |
| `rigid_finger_bend_render` | rigid finger 渲染尝试 | invalid | 历史失败渲染 |
| `silicone_material_fit` | 早期材料拟合 | superseded | 已被 corrected fit 取代 |
