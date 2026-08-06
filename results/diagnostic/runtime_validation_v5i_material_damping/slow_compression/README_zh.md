# 中文说明：results/diagnostic/runtime_validation_v5i_material_damping/slow_compression

慢压缩尝试记录；该项未完成，只保留摘要/错误。

操作上优先阅读报告和 summary，再根据 handoff/SCRIPT_ENTRYPOINTS.md 找到入口脚本；重新运行时应写入新的输出目录，避免覆盖交接结果。

## 操作方法

- 先阅读本目录中的 `final_report.md`、`final_summary.json` 或 `summary.json`，再决定是否重跑。
- 重跑实验时建议输出到新的结果目录，避免覆盖当前交接记录。
- 对 USD 文件只做打开和依赖检查；修改 USD 前先确认相对路径和引用关系。

## 文件说明

### `summary.json`

JSON 结构化记录，保存摘要、错误、审计结果或参数读回；可用脚本读取并比对字段。

操作方法：用 jq、Python json 或编辑器读取；不要手工改写历史结果，除非是在做新实验记录。
