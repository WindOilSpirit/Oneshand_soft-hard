# 中文说明：handoff_inventory

整理前盘点目录，记录原始文件、删除计划和 dry-run。

操作上优先阅读报告和 summary，再根据 handoff/SCRIPT_ENTRYPOINTS.md 找到入口脚本；重新运行时应写入新的输出目录，避免覆盖交接结果。

## 操作方法

- 先阅读本目录中的 `final_report.md`、`final_summary.json` 或 `summary.json`，再决定是否重跑。
- 重跑实验时建议输出到新的结果目录，避免覆盖当前交接记录。
- 对 USD 文件只做打开和依赖检查；修改 USD 前先确认相对路径和引用关系。

## 文件说明

### `absolute_path_references.txt`

纯文本日志或清单，记录 API、PhysX 输出、候选文件或历史说明。

操作方法：直接阅读或用 rg 搜索关键字。

### `all_files.tsv`

项目文件；用途需结合文件名和所在目录理解。

操作方法：按文件类型阅读；修改前先确认是否被脚本或 USD 引用。

### `all_python_files.txt`

纯文本日志或清单，记录 API、PhysX 输出、候选文件或历史说明。

操作方法：直接阅读或用 rg 搜索关键字。

### `all_result_directories.txt`

纯文本日志或清单，记录 API、PhysX 输出、候选文件或历史说明。

操作方法：直接阅读或用 rg 搜索关键字。

### `all_usd_files.txt`

纯文本日志或清单，记录 API、PhysX 输出、候选文件或历史说明。

操作方法：直接阅读或用 rg 搜索关键字。

### `cleanup_dry_run.txt`

纯文本日志或清单，记录 API、PhysX 输出、候选文件或历史说明。

操作方法：直接阅读或用 rg 搜索关键字。

### `cleanup_plan.tsv`

项目文件；用途需结合文件名和所在目录理解。

操作方法：按文件类型阅读；修改前先确认是否被脚本或 USD 引用。

### `directory_sizes.tsv`

项目文件；用途需结合文件名和所在目录理解。

操作方法：按文件类型阅读；修改前先确认是否被脚本或 USD 引用。

### `find_raw.tsv`

项目文件；用途需结合文件名和所在目录理解。

操作方法：按文件类型阅读；修改前先确认是否被脚本或 USD 引用。

### `initial_size.txt`

纯文本日志或清单，记录 API、PhysX 输出、候选文件或历史说明。

操作方法：直接阅读或用 rg 搜索关键字。

### `initial_tree.txt`

纯文本日志或清单，记录 API、PhysX 输出、候选文件或历史说明。

操作方法：直接阅读或用 rg 搜索关键字。

### `inventory_counts.txt`

纯文本日志或清单，记录 API、PhysX 输出、候选文件或历史说明。

操作方法：直接阅读或用 rg 搜索关键字。

### `large_files.tsv`

项目文件；用途需结合文件名和所在目录理解。

操作方法：按文件类型阅读；修改前先确认是否被脚本或 USD 引用。

### `original_size.txt`

纯文本日志或清单，记录 API、PhysX 输出、候选文件或历史说明。

操作方法：直接阅读或用 rg 搜索关键字。
