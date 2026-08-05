# 中文说明：results/records_only/bending_with_silicone_real_torque_v1

真实硅胶力矩尝试的混合历史记录，包含失败和接口决策。

本目录只保存文字、JSON、CSV 等必要记录，不保留原始渲染帧、视频或大规模扫描数据。操作上以阅读和追溯为主，不建议把这里的历史结果作为新的可运行基准。

## 操作方法

- 先阅读本目录中的 `final_report.md`、`final_summary.json` 或 `summary.json`，再决定是否重跑。
- 重跑实验时建议输出到新的结果目录，避免覆盖当前交接记录。
- 对 USD 文件只做打开和依赖检查；修改 USD 前先确认相对路径和引用关系。

## 文件说明

### `contact_only_base_part1_attempt_report.json`

项目文件；用途需结合文件名和所在目录理解。

操作方法：用 jq、Python json 或编辑器读取；不要手工改写历史结果，除非是在做新实验记录。

### `drive_torque_definition.md`

Markdown 报告，记录实验目的、方法、结论、限制和后续注意事项；优先阅读。

操作方法：用文本编辑器阅读；作为判断实验状态的首要依据。

### `interface_model_decision.md`

Markdown 报告，记录实验目的、方法、结论、限制和后续注意事项；优先阅读。

操作方法：用文本编辑器阅读；作为判断实验状态的首要依据。

### `scene_creation.json`

JSON 结构化记录，保存摘要、错误、审计结果或参数读回；可用脚本读取并比对字段。

操作方法：用 jq、Python json 或编辑器读取；不要手工改写历史结果，除非是在做新实验记录。

### `summary.json`

JSON 结构化记录，保存摘要、错误、审计结果或参数读回；可用脚本读取并比对字段。

操作方法：用 jq、Python json 或编辑器读取；不要手工改写历史结果，除非是在做新实验记录。
