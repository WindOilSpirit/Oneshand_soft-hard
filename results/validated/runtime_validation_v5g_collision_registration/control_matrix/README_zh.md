# 中文说明：results/validated/runtime_validation_v5g_collision_registration/control_matrix

C00/C01/C10/C11 对照矩阵汇总目录。

操作上优先阅读报告和 summary，再根据 handoff/SCRIPT_ENTRYPOINTS.md 找到入口脚本；重新运行时应写入新的输出目录，避免覆盖交接结果。

## 操作方法

- 先阅读本目录中的 `final_report.md`、`final_summary.json` 或 `summary.json`，再决定是否重跑。
- 重跑实验时建议输出到新的结果目录，避免覆盖当前交接记录。
- 对 USD 文件只做打开和依赖检查；修改 USD 前先确认相对路径和引用关系。

## 子目录

- `C00_official_deformable_official_plate/`：子目录，包含该部分的输入、输出或交接记录；进入后阅读其中的 README_zh.md。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `C01_official_deformable_v5f_plate/`：子目录，包含该部分的输入、输出或交接记录；进入后阅读其中的 README_zh.md。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `C10_custom_coupon_official_plate/`：子目录，包含该部分的输入、输出或交接记录；进入后阅读其中的 README_zh.md。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `C11_custom_coupon_v5f_plate/`：子目录，包含该部分的输入、输出或交接记录；进入后阅读其中的 README_zh.md。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `M0_density_binding/`：子目录，包含该部分的输入、输出或交接记录；进入后阅读其中的 README_zh.md。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `M1_explicit_mass/`：子目录，包含该部分的输入、输出或交接记录；进入后阅读其中的 README_zh.md。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。

## 文件说明

### `comparison.csv`

CSV 数值表，保存轨迹、对照矩阵、测量值或参数扫描摘要；适合用 pandas/表格软件查看。

操作方法：用 pandas、LibreOffice 或文本工具查看；新仿真输出应写到新的结果目录，避免覆盖。
