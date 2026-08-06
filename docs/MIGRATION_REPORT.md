# Migration Report

## 1. 整理前项目大小

```text
32M
```

整理前非 `.git` 文件数量：

```text
534
```

## 2. 整理后大小

```text
32M
```

整理后非 `.git` 文件数量：

```text
556
```

文件数增加来自新增 README、迁移文档、环境摘要、工具脚本和空目录占位 `.gitkeep`。

## 3. 删除文件数量

```text
0
```

本次未发现 `__pycache__`、`.pyc`、core dump、临时缓存或临时日志需要删除。验证过程中由 `compileall` 生成的 `__pycache__` 已清理。

## 4. 保留实验数量

```text
37
```

分类后：

- `results/validated/`: 6 个实验目录
- `results/diagnostic/`: 13 个实验/诊断目录
- `results/historical/`: 18 个历史目录

## 5. Isaac Sim 版本

源机器记录：

```text
isaacsim==6.0.1.0
isaacsim-app==6.0.1.0
isaacsim-kernel==6.0.1.0
isaacsim-core==6.0.1.0
isaacsim-gui==6.0.1.0
isaacsim.__version__= <not set>
```

## 6. Python 版本

源记录：

```text
Python 3.12.3
```

当前 Isaac Sim conda Python 检查：

```text
Python 3.12.13
```

## 7. GPU

源机器记录：

```text
NVIDIA GeForce RTX 4080, driver 595.71.05, CUDA Version 13.2
```

当前迁移整理时，实时 `nvidia-smi` 查询不可用，因此 GPU 信息采用原始 `environment/nvidia_smi.txt` 记录。

## 8. 已知兼容风险

目标机器 Isaac Sim 版本未知。强相关风险包括：

- deformable API
- OmniPhysicsDeformableBodyAPI
- Warp tensor API
- Articulation API
- SimulationManager API
- PhysX schema

详见 `COMPATIBILITY.md`。

## 9. 新机器启动步骤

```bash
cd /path/to/hybrid_finger_sim
export HYBRID_FINGER_SIM_ROOT=/path/to/hybrid_finger_sim
python tools/check_environment.py
python tools/check_usd_dependencies.py assets/hybrid_finger/usd/coupon_plate_v5h_H00_official_rebuilt_custom_coupon.usd
python tools/run_smoke_test.py
```

如果普通 `python` 不能导入 Isaac Sim 或 `pxr`，请改用目标机器 Isaac Sim 自带 Python。

## 10. 当前项目状态

项目已整理为迁移交接结构：

- 保留 `assets/`、`scripts/`、`configs/`、`docs/`、`results/`、`environment/`。
- 新增 `tools/` 环境和 USD 检查工具。
- 结果目录已分为 `validated`、`diagnostic`、`historical`。
- 文本类文件中的源机器绝对路径前缀已替换为 `PROJECT_ROOT`。
- 未修改物理参数、USD 结构或实验结论。

## 验证记录

在当前机器使用 Isaac Sim conda Python 完成：

```text
tools/check_environment.py: runnable, pxr PASS, omni PASS
tools/check_usd_dependencies.py H00 USD: PASS
tools/run_smoke_test.py: PASS
python -m compileall tools scripts: PASS
```
