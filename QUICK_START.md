# Quick Start

## Step 1: 确认 Isaac Sim 安装

目标机器需要已经安装 NVIDIA Isaac Sim。版本可以不同，但必须先通过环境检查确认 Python 模块可用。

如果普通 `python` 不能导入 Isaac Sim，请使用 Isaac Sim 自带 Python，例如：

```bash
/path/to/isaacsim/python.sh tools/check_environment.py
```

## Step 2: 进入项目

```bash
cd /path/to/hybrid_finger_sim
```

## Step 3: 设置环境变量

```bash
export HYBRID_FINGER_SIM_ROOT=/path/to/hybrid_finger_sim
```

## Step 4: 运行环境检查

```bash
python tools/check_environment.py
```

关注 `pxr`、`Isaac Sim`、`omni`、`CUDA/GPU` 输出。如果 `pxr` 失败，说明当前 Python 不是 Isaac Sim 可用环境。

## Step 5: 打开一个 USD 测试

在 Isaac Sim GUI 中打开：

```text
assets/hybrid_finger/usd/coupon_plate_v5h_H00_official_rebuilt_custom_coupon.usd
```

也可以命令行检查：

```bash
python tools/check_usd_dependencies.py assets/hybrid_finger/usd/coupon_plate_v5h_H00_official_rebuilt_custom_coupon.usd
```

## Step 6: 运行 smoke test

```bash
python tools/run_smoke_test.py
```

该 smoke test 不运行完整仿真，只检查 `pxr`、USD 打开、基础 rigid articulation schema 和脚本调用能力。

## Step 7: 复现短基准

只有 smoke test 通过后，再考虑运行短验证基线：

```bash
python scripts/validation/validate_exact_physics_steps_v5e.py
python scripts/validation/rebuild_custom_coupon_official_v5h.py
python scripts/validation/validate_minimal_prismatic_drive_v5m.py --case G03
```

不要把完整硅胶弯曲、渲染或参数扫描作为第一次运行入口。
