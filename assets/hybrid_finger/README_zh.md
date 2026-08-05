# 中文说明：assets/hybrid_finger

混合手指相关资产的集合目录。

操作上优先阅读报告和 summary，再根据 handoff/SCRIPT_ENTRYPOINTS.md 找到入口脚本；重新运行时应写入新的输出目录，避免覆盖交接结果。

## 操作方法

- 先阅读本目录中的 `final_report.md`、`final_summary.json` 或 `summary.json`，再决定是否重跑。
- 重跑实验时建议输出到新的结果目录，避免覆盖当前交接记录。
- 对 USD 文件只做打开和依赖检查；修改 USD 前先确认相对路径和引用关系。

## 子目录

- `cad_source/`：原始 CAD 交接资产目录，主要用于追溯几何来源，不建议直接修改。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `usd/`：Isaac Sim 可打开的 USD 场景目录，包含各验证实验的最小场景。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。

## 文件说明

本目录当前没有直接文件，主要通过子目录组织内容。
