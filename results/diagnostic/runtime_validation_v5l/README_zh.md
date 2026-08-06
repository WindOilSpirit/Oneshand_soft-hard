# 中文说明：results/diagnostic/runtime_validation_v5l

阻尼、碰撞兼容性和 prismatic plate 诊断，记录 PhysxBaseDeformableBodyAPI 破坏 H00 接触的结论。 当前状态：部分有效或诊断用途。

操作上优先阅读报告和 summary，再根据 handoff/SCRIPT_ENTRYPOINTS.md 找到入口脚本；重新运行时应写入新的输出目录，避免覆盖交接结果。

## 操作方法

- 推荐入口脚本：`python scripts/validation/validate_damping_collision_and_prismatic_plate_v5l.py`。
- 先阅读本目录中的 `final_report.md`、`final_summary.json` 或 `summary.json`，再决定是否重跑。
- 重跑实验时建议输出到新的结果目录，避免覆盖当前交接记录。
- 对 USD 文件只做打开和依赖检查；修改 USD 前先确认相对路径和引用关系。

## 子目录

- `damping_collision_compatibility/`：阻尼与碰撞兼容性子测试记录。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `prismatic_plate_free_motion/`：prismatic plate 自由运动子测试记录。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。

## 文件说明

### `final_report.md`

Markdown 报告，记录实验目的、方法、结论、限制和后续注意事项；优先阅读。

操作方法：用文本编辑器阅读；作为判断实验状态的首要依据。

### `final_summary.json`

JSON 结构化记录，保存摘要、错误、审计结果或参数读回；可用脚本读取并比对字段。

操作方法：用 jq、Python json 或编辑器读取；不要手工改写历史结果，除非是在做新实验记录。
