# 中文说明：results/diagnostic/runtime_validation_v5i_material_damping

Ecoflex 材料刚度/阻尼诊断，Young modulus 趋势有效，阻尼作用未证明。 当前状态：部分有效或诊断用途。

操作上优先阅读报告和 summary，再根据 handoff/SCRIPT_ENTRYPOINTS.md 找到入口脚本；重新运行时应写入新的输出目录，避免覆盖交接结果。

## 操作方法

- 推荐入口脚本：`python scripts/validation/validate_ecoflex_material_damping_v5i.py`。
- 先阅读本目录中的 `final_report.md`、`final_summary.json` 或 `summary.json`，再决定是否重跑。
- 重跑实验时建议输出到新的结果目录，避免覆盖当前交接记录。
- 对 USD 文件只做打开和依赖检查；修改 USD 前先确认相对路径和引用关系。

## 子目录

- `relaxation_D0/`：材料阻尼 D0 松弛子案例。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `relaxation_D1/`：材料阻尼 D1 松弛子案例。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `relaxation_D2/`：材料阻尼 D2 松弛子案例。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `slow_compression/`：慢压缩尝试记录；该项未完成，只保留摘要/错误。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `stiffness_E_double/`：Young modulus 为目标两倍的刚度子案例。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `stiffness_E_half/`：Young modulus 为目标一半的刚度子案例。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `stiffness_E_target/`：Young modulus 目标值刚度子案例。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。

## 文件说明

### `comparison.csv`

CSV 数值表，保存轨迹、对照矩阵、测量值或参数扫描摘要；适合用 pandas/表格软件查看。

操作方法：用 pandas、LibreOffice 或文本工具查看；新仿真输出应写到新的结果目录，避免覆盖。

### `final_report.md`

Markdown 报告，记录实验目的、方法、结论、限制和后续注意事项；优先阅读。

操作方法：用文本编辑器阅读；作为判断实验状态的首要依据。

### `final_summary.json`

JSON 结构化记录，保存摘要、错误、审计结果或参数读回；可用脚本读取并比对字段。

操作方法：用 jq、Python json 或编辑器读取；不要手工改写历史结果，除非是在做新实验记录。

### `material_readback.json`

JSON 结构化记录，保存摘要、错误、审计结果或参数读回；可用脚本读取并比对字段。

操作方法：用 jq、Python json 或编辑器读取；不要手工改写历史结果，除非是在做新实验记录。
