# 中文说明：results/validated/runtime_validation_v5e_exact_steps

精确物理步核心验证，确认 SimulationManager.step(steps=1) 和速度单位行为。 当前状态：已验证基础基准。

操作上优先阅读报告和 summary，再根据 handoff/SCRIPT_ENTRYPOINTS.md 找到入口脚本；重新运行时应写入新的输出目录，避免覆盖交接结果。

## 操作方法

- 推荐入口脚本：`python scripts/validation/validate_exact_physics_steps_v5e.py`。
- 先阅读本目录中的 `final_report.md`、`final_summary.json` 或 `summary.json`，再决定是否重跑。
- 重跑实验时建议输出到新的结果目录，避免覆盖当前交接记录。
- 对 USD 文件只做打开和依赖检查；修改 USD 前先确认相对路径和引用关系。

## 文件说明

### `callback_step_log.csv`

CSV 数值表，保存轨迹、对照矩阵、测量值或参数扫描摘要；适合用 pandas/表格软件查看。

操作方法：用 pandas、LibreOffice 或文本工具查看；新仿真输出应写到新的结果目录，避免覆盖。

### `current_damping_case.csv`

CSV 数值表，保存轨迹、对照矩阵、测量值或参数扫描摘要；适合用 pandas/表格软件查看。

操作方法：用 pandas、LibreOffice 或文本工具查看；新仿真输出应写到新的结果目录，避免覆盖。

### `damping_readback.csv`

CSV 数值表，保存轨迹、对照矩阵、测量值或参数扫描摘要；适合用 pandas/表格软件查看。

操作方法：用 pandas、LibreOffice 或文本工具查看；新仿真输出应写到新的结果目录，避免覆盖。

### `damping_readback.json`

项目文件；用途需结合文件名和所在目录理解。

操作方法：用 jq、Python json 或编辑器读取；不要手工改写历史结果，除非是在做新实验记录。

### `final_report.md`

Markdown 报告，记录实验目的、方法、结论、限制和后续注意事项；优先阅读。

操作方法：用文本编辑器阅读；作为判断实验状态的首要依据。

### `final_summary.json`

JSON 结构化记录，保存摘要、错误、审计结果或参数读回；可用脚本读取并比对字段。

操作方法：用 jq、Python json 或编辑器读取；不要手工改写历史结果，除非是在做新实验记录。

### `outer_loop_step_audit.csv`

CSV 数值表，保存轨迹、对照矩阵、测量值或参数扫描摘要；适合用 pandas/表格软件查看。

操作方法：用 pandas、LibreOffice 或文本工具查看；新仿真输出应写到新的结果目录，避免覆盖。

### `physxschema_deformable_methods.txt`

纯文本日志或清单，记录 API、PhysX 输出、候选文件或历史说明。

操作方法：直接阅读或用 rg 搜索关键字。

### `zero_damping_case.csv`

CSV 数值表，保存轨迹、对照矩阵、测量值或参数扫描摘要；适合用 pandas/表格软件查看。

操作方法：用 pandas、LibreOffice 或文本工具查看；新仿真输出应写到新的结果目录，避免覆盖。

### `zero_damping_small_velocity_case.csv`

CSV 数值表，保存轨迹、对照矩阵、测量值或参数扫描摘要；适合用 pandas/表格软件查看。

操作方法：用 pandas、LibreOffice 或文本工具查看；新仿真输出应写到新的结果目录，避免覆盖。
