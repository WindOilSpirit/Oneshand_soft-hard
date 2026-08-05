# 中文说明：assets/hybrid_finger/cad_source

原始 CAD 交接资产目录，主要用于追溯几何来源，不建议直接修改。

操作上优先阅读报告和 summary，再根据 handoff/SCRIPT_ENTRYPOINTS.md 找到入口脚本；重新运行时应写入新的输出目录，避免覆盖交接结果。

## 操作方法

- 先阅读本目录中的 `final_report.md`、`final_summary.json` 或 `summary.json`，再决定是否重跑。
- 重跑实验时建议输出到新的结果目录，避免覆盖当前交接记录。
- 对 USD 文件只做打开和依赖检查；修改 USD 前先确认相对路径和引用关系。

## 子目录

- `soft_hard_package/`：SolidWorks 原始零件和装配文件目录。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。

## 文件说明

### `soft_hard.zip`

CAD 源文件压缩包，仅用于资产追溯和迁移，不应在仿真中直接修改。

操作方法：只作为源资产保留；不建议在交接目录内直接编辑。
