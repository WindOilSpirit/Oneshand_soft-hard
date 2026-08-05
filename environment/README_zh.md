# 中文说明：environment

环境记录目录，只保存版本和依赖清单，不包含 conda 环境本体。

这些文件只用于重建环境参考，不包含 conda、Isaac Sim、CUDA 或驱动本体。迁移时按清单另行安装依赖。

## 操作方法

- 先阅读本目录中的 `final_report.md`、`final_summary.json` 或 `summary.json`，再决定是否重跑。
- 重跑实验时建议输出到新的结果目录，避免覆盖当前交接记录。
- 对 USD 文件只做打开和依赖检查；修改 USD 前先确认相对路径和引用关系。

## 文件说明

### `conda_environment.yml`

YAML 配置文件，定义实验参数、材料参数或协议字段。

操作方法：作为脚本输入配置读取；修改前复制新版本并记录差异。

### `git_commit.txt`

纯文本日志或清单，记录 API、PhysX 输出、候选文件或历史说明。

操作方法：直接阅读或用 rg 搜索关键字。

### `git_status.txt`

纯文本日志或清单，记录 API、PhysX 输出、候选文件或历史说明。

操作方法：直接阅读或用 rg 搜索关键字。

### `isaac_sim_version.txt`

纯文本日志或清单，记录 API、PhysX 输出、候选文件或历史说明。

操作方法：直接阅读或用 rg 搜索关键字。

### `nvidia_smi.txt`

纯文本日志或清单，记录 API、PhysX 输出、候选文件或历史说明。

操作方法：直接阅读或用 rg 搜索关键字。

### `pip_freeze.txt`

纯文本日志或清单，记录 API、PhysX 输出、候选文件或历史说明。

操作方法：直接阅读或用 rg 搜索关键字。

### `python_version.txt`

纯文本日志或清单，记录 API、PhysX 输出、候选文件或历史说明。

操作方法：直接阅读或用 rg 搜索关键字。
