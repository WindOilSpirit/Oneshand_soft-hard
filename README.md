# Hybrid Finger Simulation Project

## 1. 项目简介

本项目使用 NVIDIA Isaac Sim 对硅胶包覆绳驱灵巧手指进行仿真研究。

研究内容包括：

- 刚柔耦合结构；
- deformable silicone；
- rigid articulation；
- joint drive；
- torque measurement；
- contact interaction。

当前项目状态：

已完成：

- Isaac Sim 环境配置；
- mm 单位系统验证；
- physics timestep 验证；
- deformable coupon 验证；
- rigid joint drive 验证；
- 单关节 theta2 弯曲测试。

未完成：

- 完整可靠硅胶包覆手指动态仿真；
- 软硬接触真实力矩标定；
- sim2real 验证。

## 2. 项目结构

```text
hybrid_finger_sim/
├── assets/                  # CAD 来源、USD 场景和未来 mesh/material 扩展目录
├── configs/                 # 材料、力矩协议、历史实验配置
├── docs/                    # 实验索引、迁移说明、物理和问题记录
├── environment/             # 当前机器环境记录和依赖清单
├── results/
│   ├── validated/           # 当前可作为基线的结果
│   ├── diagnostic/          # 诊断和部分有效结果
│   └── historical/          # 历史失败、过时或辅助记录
├── scripts/
│   ├── validation/          # 验证和审计入口
│   ├── experiments/         # 实验、分析、渲染和历史运行入口
│   └── utilities/           # 构建、转换、修复和辅助脚本
└── tools/                   # 迁移后环境和 USD 检查工具
```

## 3. 迁移使用方式

复制整个项目目录到目标机器，不要只复制 USD 或 scripts。进入项目后设置：

```bash
export HYBRID_FINGER_SIM_ROOT=/path/to/hybrid_finger_sim
```

使用目标机器独立安装的 Isaac Sim Python 运行检查：

```bash
python tools/check_environment.py
python tools/check_usd_dependencies.py assets/hybrid_finger/usd/coupon_plate_v5h_H00_official_rebuilt_custom_coupon.usd
python tools/run_smoke_test.py
```

如果普通 `python` 不能导入 Isaac Sim/pxr，请改用 Isaac Sim 自带 Python。

## 4. 推荐基线

优先查看和复现：

- `results/validated/unit_timing_v4`
- `results/validated/runtime_validation_v5e_exact_steps`
- `results/validated/runtime_validation_v5g_collision_registration`
- `results/validated/runtime_validation_v5h_official_coupon_rebuild`
- `results/validated/runtime_validation_v5m`
- `results/validated/single_finger_bend_torque`

其中 `single_finger_bend_torque` 是 rigid fallback 数值记录，不是可靠硅胶物理结果。

## 5. 重要限制

不要把以下历史结果解释为成功物理结果：

- `single_finger_bend_torque_with_silicone`
- 旧的约 `29.75 N*m` 力矩峰值
- corrected visual gate
- 失败渲染目录
- 未校准 torque API 的完整硅胶力矩解释

目标机器 Isaac Sim 版本未知时，先阅读 `COMPATIBILITY.md`，再运行 `QUICK_START.md` 中的检查流程。
