# 中文说明：results/validated/unit_timing_v4

单位、时间步和早期力矩通道审计基准。用于确认毫米制、dt=0.002 s 和旧结果失效原因。 当前状态：已验证基础基准。

操作上优先阅读报告和 summary，再根据 handoff/SCRIPT_ENTRYPOINTS.md 找到入口脚本；重新运行时应写入新的输出目录，避免覆盖交接结果。

## 操作方法

- 推荐入口脚本：`python scripts/validation/validate_units_timing_v4.py`。
- 先阅读本目录中的 `final_report.md`、`final_summary.json` 或 `summary.json`，再决定是否重跑。
- 重跑实验时建议输出到新的结果目录，避免覆盖当前交接记录。
- 对 USD 文件只做打开和依赖检查；修改 USD 前先确认相对路径和引用关系。

## 子目录

- `timing_audit/`：时间步和 runtime 读回审计子目录。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `torque_calibration/`：力矩单位换算和理论/测量对照子目录。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `u1_mm/`：U1 毫米制修正场景的单位换算记录。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `u2_coupon/`：U2 SI coupon 构建记录。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。

## 文件说明

### `dimension_audit.md`

项目文件；用途需结合文件名和所在目录理解。

操作方法：用文本编辑器阅读；作为判断实验状态的首要依据。

### `dimension_table.csv`

CSV 数值表，保存轨迹、对照矩阵、测量值或参数扫描摘要；适合用 pandas/表格软件查看。

操作方法：用 pandas、LibreOffice 或文本工具查看；新仿真输出应写到新的结果目录，避免覆盖。

### `final_report.md`

Markdown 报告，记录实验目的、方法、结论、限制和后续注意事项；优先阅读。

操作方法：用文本编辑器阅读；作为判断实验状态的首要依据。

### `old_results_invalid_for_physical_interpretation.txt`

纯文本日志或清单，记录 API、PhysX 输出、候选文件或历史说明。

操作方法：直接阅读或用 rg 搜索关键字。

### `part3_collider_audit.csv`

CSV 数值表，保存轨迹、对照矩阵、测量值或参数扫描摘要；适合用 pandas/表格软件查看。

操作方法：用 pandas、LibreOffice 或文本工具查看；新仿真输出应写到新的结果目录，避免覆盖。

### `part3_collider_report.md`

Markdown 报告，记录实验目的、方法、结论、限制和后续注意事项；优先阅读。

操作方法：用文本编辑器阅读；作为判断实验状态的首要依据。

### `u1_u2_validation.csv`

CSV 数值表，保存轨迹、对照矩阵、测量值或参数扫描摘要；适合用 pandas/表格软件查看。

操作方法：用 pandas、LibreOffice 或文本工具查看；新仿真输出应写到新的结果目录，避免覆盖。

### `u1_u2_validation.json`

项目文件；用途需结合文件名和所在目录理解。

操作方法：用 jq、Python json 或编辑器读取；不要手工改写历史结果，除非是在做新实验记录。
