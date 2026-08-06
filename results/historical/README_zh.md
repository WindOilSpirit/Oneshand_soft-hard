# 中文说明：results/records_only

历史实验文字记录目录，只保留报告、摘要和错误信息，不保留大规模数据。

本目录只保存文字、JSON、CSV 等必要记录，不保留原始渲染帧、视频或大规模扫描数据。操作上以阅读和追溯为主，不建议把这里的历史结果作为新的可运行基准。

## 操作方法

- 先阅读本目录中的 `final_report.md`、`final_summary.json` 或 `summary.json`，再决定是否重跑。
- 重跑实验时建议输出到新的结果目录，避免覆盖当前交接记录。
- 对 USD 文件只做打开和依赖检查；修改 USD 前先确认相对路径和引用关系。

## 子目录

- `ball_indentation/`：球压入材料标定历史记录。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `bending_torque_with_silicone_surrogate_v1/`：硅胶替代模型弯曲力矩历史记录。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `bending_with_silicone_real_torque_v1/`：真实硅胶力矩尝试的混合历史记录，包含失败和接口决策。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `bending_with_silicone_v1/`：早期硅胶弯曲历史记录，只保留刚性基线审计。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `cad_overlap_check_updated/`：更新 CAD 后的重叠检查历史记录。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `contact_exploration/`：接触探索历史记录。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `contact_torque_v3/`：接触力矩 v3 历史/混合记录。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `rigid_bending_sim_v1/`：刚性弯曲仿真 v1 历史摘要。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `rigid_bending_torque_v1/`：刚性弯曲力矩 v1 历史摘要。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `rigid_finger_bend_render/`：失败渲染记录，仅保留错误。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `rigid_finger_bend_render_from_golden/`：从 golden 场景渲染的失败/历史记录。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `rigid_finger_theta2_plus10_render/`：theta2 +10 度渲染失败记录。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `runtime_validation_v5/`：运行时验证 v5 的早期混合历史。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `runtime_validation_v5b/`：v5b 运行时验证历史。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `runtime_validation_v5f_impact/`：v5f impact 失败/无效记录。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `runtime_validation_v5j/`：v5j 阻尼/kinematic target 诊断历史。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `runtime_validation_v5k/`：v5k legacy damping/kinematic target 诊断历史。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `runtime_validation_v5n/`：v5n prismatic plate coupon compression 未完成历史。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `silicone_material_fit/`：已被 corrected Ecoflex0010 fit 取代的旧材料拟合。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `silicone_material_v1_tests/`：硅胶材料 v1 测试历史记录。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `single_finger_bend_torque_with_silicone/`：带硅胶单指弯曲尝试，无效；数值完成但物理硅胶渲染错位。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `static_joint_plus20_render/`：静态关节 +20 度渲染历史元数据。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。

## 文件说明

本目录当前没有直接文件，主要通过子目录组织内容。
