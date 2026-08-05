# 中文说明：results

精简后的结果目录，保留已验证基准、诊断记录和历史 records_only。

操作上优先阅读报告和 summary，再根据 handoff/SCRIPT_ENTRYPOINTS.md 找到入口脚本；重新运行时应写入新的输出目录，避免覆盖交接结果。

## 操作方法

- 先阅读本目录中的 `final_report.md`、`final_summary.json` 或 `summary.json`，再决定是否重跑。
- 重跑实验时建议输出到新的结果目录，避免覆盖当前交接记录。
- 对 USD 文件只做打开和依赖检查；修改 USD 前先确认相对路径和引用关系。

## 子目录

- `records_only/`：历史实验文字记录目录，只保留报告、摘要和错误信息，不保留大规模数据。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `runtime_validation_v5c_placement/`：坐标放置诊断，记录 USD 坐标、世界坐标和 PhysX 运行时坐标差异。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `runtime_validation_v5d_state/`：deformable 节点状态和生命周期验证，包含 kinematic target、拓扑和速度标定记录。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `runtime_validation_v5e_exact_steps/`：精确物理步核心验证，确认 SimulationManager.step(steps=1) 和速度单位行为。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `runtime_validation_v5g_collision_registration/`：刚体-可变形体碰撞注册矩阵，保留 C00/C01/C10/C11 对照和相关审计。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `runtime_validation_v5h_official_coupon_rebuild/`：H00 official coupon 重建结果，是当前最重要的可变形体成功接触基准之一。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `runtime_validation_v5i_material_damping/`：Ecoflex 材料刚度/阻尼诊断，Young modulus 趋势有效，阻尼作用未证明。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `runtime_validation_v5l/`：阻尼、碰撞兼容性和 prismatic plate 诊断，记录 PhysxBaseDeformableBodyAPI 破坏 H00 接触的结论。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `runtime_validation_v5m/`：G00-G04 Prismatic Joint Drive 基准，证明 prismatic drive 路径可运行。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `silicone_material_fit_corrected/`：修正后的 Ecoflex0010 材料拟合记录，用于材料参数追溯。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `silicone_material_fit_uncertainty/`：低应变测量不确定性审计，用于解释材料拟合可靠范围。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `silicone_material_v1/`：第一版硅胶材料写入和读回记录。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `single_finger_bend_torque/`：单指 theta2 刚性 fallback 数值弯曲记录；不是有效硅胶物理结果。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `torque_debug_file_manifest/`：力矩相关候选文件和依赖人工清单。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `torque_protocol_design/`：力矩测量协议设计和实施检查表。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `unit_timing_v4/`：单位、时间步和早期力矩通道审计基准。用于确认毫米制、dt=0.002 s 和旧结果失效原因。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。

## 文件说明

本目录当前没有直接文件，主要通过子目录组织内容。
