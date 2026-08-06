# 中文说明：results/validated/single_finger_bend_torque

单指 theta2 刚性 fallback 数值弯曲记录；不是有效硅胶物理结果。 当前状态：部分有效或诊断用途。

操作上优先阅读报告和 summary，再根据 handoff/SCRIPT_ENTRYPOINTS.md 找到入口脚本；重新运行时应写入新的输出目录，避免覆盖交接结果。

## 操作方法

- 推荐入口脚本：`python scripts/experiments/run_single_finger_bend_torque.py`。
- 先阅读本目录中的 `final_report.md`、`final_summary.json` 或 `summary.json`，再决定是否重跑。
- 重跑实验时建议输出到新的结果目录，避免覆盖当前交接记录。
- 对 USD 文件只做打开和依赖检查；修改 USD 前先确认相对路径和引用关系。

## 文件说明

### `final_report.md`

Markdown 报告，记录实验目的、方法、结论、限制和后续注意事项；优先阅读。

操作方法：用文本编辑器阅读；作为判断实验状态的首要依据。

### `run_error.json`

JSON 结构化记录，保存摘要、错误、审计结果或参数读回；可用脚本读取并比对字段。

操作方法：用 jq、Python json 或编辑器读取；不要手工改写历史结果，除非是在做新实验记录。

### `silicone_enabled_failure.json`

JSON 结构化记录，保存摘要、错误、审计结果或参数读回；可用脚本读取并比对字段。

操作方法：用 jq、Python json 或编辑器读取；不要手工改写历史结果，除非是在做新实验记录。

### `single_bend_torque.csv`

CSV 数值表，保存轨迹、对照矩阵、测量值或参数扫描摘要；适合用 pandas/表格软件查看。

操作方法：用 pandas、LibreOffice 或文本工具查看；新仿真输出应写到新的结果目录，避免覆盖。

### `single_finger_bend_torque_scene_rigid_fallback.usd`

USD 场景文件，可用 Isaac Sim 打开；保持相对路径，不要直接覆盖原始资产。

操作方法：用 Isaac Sim 6.0.1 或 pxr.Usd 打开检查；迁移后先确认依赖解析通过。

### `summary.json`

JSON 结构化记录，保存摘要、错误、审计结果或参数读回；可用脚本读取并比对字段。

操作方法：用 jq、Python json 或编辑器读取；不要手工改写历史结果，除非是在做新实验记录。
