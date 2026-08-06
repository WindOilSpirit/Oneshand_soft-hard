# 中文说明：results/validated/runtime_validation_v5m

G00-G04 Prismatic Joint Drive 基准，证明 prismatic drive 路径可运行。 当前状态：已验证基础基准。

操作上优先阅读报告和 summary，再根据 handoff/SCRIPT_ENTRYPOINTS.md 找到入口脚本；重新运行时应写入新的输出目录，避免覆盖交接结果。

## 操作方法

- 推荐入口脚本：`python scripts/validation/validate_minimal_prismatic_drive_v5m.py --case G03`。
- 先阅读本目录中的 `final_report.md`、`final_summary.json` 或 `summary.json`，再决定是否重跑。
- 重跑实验时建议输出到新的结果目录，避免覆盖当前交接记录。
- 对 USD 文件只做打开和依赖检查；修改 USD 前先确认相对路径和引用关系。

## 子目录

- `G00_free_rigid_body/`：G00 自由刚体子案例。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `G01_passive_prismatic/`：G01 被动 prismatic joint 子案例。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `G02_official_constant_drive/`：G02 官方 constant drive 子案例。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `G03_runtime_target_drive/`：G03 runtime target drive 子案例，推荐 smoke test。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `G04_project_plate/`：G04 project plate 子案例。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。

## 文件说明

### `final_report.md`

Markdown 报告，记录实验目的、方法、结论、限制和后续注意事项；优先阅读。

操作方法：用文本编辑器阅读；作为判断实验状态的首要依据。

### `final_summary.json`

JSON 结构化记录，保存摘要、错误、审计结果或参数读回；可用脚本读取并比对字段。

操作方法：用 jq、Python json 或编辑器读取；不要手工改写历史结果，除非是在做新实验记录。

### `schema_inventory.json`

项目文件；用途需结合文件名和所在目录理解。

操作方法：用 jq、Python json 或编辑器读取；不要手工改写历史结果，除非是在做新实验记录。
