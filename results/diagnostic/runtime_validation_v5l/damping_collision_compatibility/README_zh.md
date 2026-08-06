# 中文说明：results/diagnostic/runtime_validation_v5l/damping_collision_compatibility

阻尼与碰撞兼容性子测试记录。

操作上优先阅读报告和 summary，再根据 handoff/SCRIPT_ENTRYPOINTS.md 找到入口脚本；重新运行时应写入新的输出目录，避免覆盖交接结果。

## 操作方法

- 先阅读本目录中的 `final_report.md`、`final_summary.json` 或 `summary.json`，再决定是否重跑。
- 重跑实验时建议输出到新的结果目录，避免覆盖当前交接记录。
- 对 USD 文件只做打开和依赖检查；修改 USD 前先确认相对路径和引用关系。

## 子目录

- `DC0_baseline/`：子目录，包含该部分的输入、输出或交接记录；进入后阅读其中的 README_zh.md。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `DC1_current_zero/`：子目录，包含该部分的输入、输出或交接记录；进入后阅读其中的 README_zh.md。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `DC2_current_settling/`：子目录，包含该部分的输入、输出或交接记录；进入后阅读其中的 README_zh.md。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。

## 文件说明

本目录当前没有直接文件，主要通过子目录组织内容。
