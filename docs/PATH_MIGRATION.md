# Path Migration

## 目标

消除当前机器路径依赖，使项目可以移动到另一台已独立安装 Isaac Sim 的电脑。

## 已处理

- 将脚本目录整理为 `scripts/validation`、`scripts/experiments`、`scripts/utilities`。
- 将结果目录整理为 `results/validated`、`results/diagnostic`、`results/historical`。
- 将文本类文件中的源机器绝对路径前缀 `PROJECT_ROOT` 作为占位符记录。
- 将脚本中的项目根目录 fallback 改为向上查找项目 README；仍推荐显式设置 `HYBRID_FINGER_SIM_ROOT`。
- 保留 USD、Python 脚本、YAML 配置、CSV 数据、JSON 报告和 MD 文档。

## 修改类型

| 类型 | 处理 |
| - | - |
| `.py` | 移动到分类目录，修正项目根目录 fallback 和脚本引用路径 |
| `.yaml`/`.yml` | 扫描绝对路径，无物理参数变更 |
| `.json` | 将源机器绝对路径文本替换为 `PROJECT_ROOT` |
| `.md` | 更新新结构说明和路径引用 |
| `.sh` | 扫描绝对路径 |

## 未处理为代码适配的问题

没有修改 Isaac Sim API 调用、PhysX schema、材料参数、USD 内容或实验结论。目标机器版本不一致导致的 API 问题需要单独处理。
