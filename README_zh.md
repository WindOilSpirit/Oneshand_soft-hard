# 中文说明：.

这是 Isaac Sim 混合手指仿真的精简交接版，已经去除了大量重复测试、渲染帧和无效扫描数据。当前目录保留了继续运行所需的脚本、USD、CAD 来源、配置、环境清单、验证结果和交接报告。

新接手时应先阅读 handoff/README_HANDOFF.md 和 handoff/SCRIPT_ENTRYPOINTS.md，再从 exact step、H00 official coupon、G03 prismatic drive 这类短基准开始验证。不要把旧硅胶弯曲、失败渲染或 corrected visual gate 当作成功物理结果。

## 操作方法

1. 进入项目根目录：`cd PROJECT_ROOT`。
2. 设置迁移根目录：`export HYBRID_FINGER_SIM_ROOT=PROJECT_ROOT`。
3. 使用 Isaac Sim 6.0.1 对应 Python 环境运行脚本。
4. 首次接手建议先运行短基准，不要先运行完整硅胶弯曲、渲染、视频或参数扫描。

## 项目进度

已验证的基础基准包括：单位与时间步、deformable 节点状态、精确物理步、刚体-可变形体碰撞注册矩阵、H00 official coupon 重建，以及 G00-G04 Prismatic Joint Drive。对应结果目录分别是 `results/validated/unit_timing_v4`、`results/diagnostic/runtime_validation_v5d_state`、`results/validated/runtime_validation_v5e_exact_steps`、`results/validated/runtime_validation_v5g_collision_registration`、`results/validated/runtime_validation_v5h_official_coupon_rebuild` 和 `results/validated/runtime_validation_v5m`。

仍未完成的部分包括：正确完整硅胶包覆、稳定软硬耦合、可信带硅胶力矩、同一次物理运行中的正确真实渲染，以及力矩 API 独立校准。`single_finger_bend_torque_with_silicone`、旧约 `29.75 N*m` 结果和 corrected visual gate 都不能作为成功物理结果使用。

## 首次仿真顺序

1. 先读 `handoff/README_HANDOFF.md`、`handoff/SCRIPT_ENTRYPOINTS.md`、`handoff/VALIDATED_COMPONENTS.md` 和 `handoff/OPEN_PROBLEMS.md`。
2. 做轻量 smoke test：`python scripts/validation/validate_exact_physics_steps_v5e.py`。
3. 验证 deformable coupon 基准：`python scripts/validation/rebuild_custom_coupon_official_v5h.py`。
4. 验证 prismatic drive 基准：`python scripts/validation/validate_minimal_prismatic_drive_v5m.py --case G03`。
5. 只有上述基准通过后，再基于 `runtime_validation_v5h_official_coupon_rebuild`、`runtime_validation_v5g_collision_registration` 和 `runtime_validation_v5l` 继续软硬耦合开发。

## 子目录

- `assets/`：项目资产目录，保存 CAD 来源文件和 USD 场景资产。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `configs/`：配置文件目录，包含材料参数、力矩协议和历史实验配置。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `docs/`：人工整理的项目文档目录。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `environment/`：环境记录目录，只保存版本和依赖清单，不包含 conda 环境本体。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `handoff/`：交接目录，包含实验索引、依赖审计、清理报告和验证摘要。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `handoff_inventory/`：整理前盘点目录，记录原始文件、删除计划和 dry-run。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `results/`：精简后的结果目录，保留已验证基准、诊断记录和历史 records_only。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。
- `scripts/`：脚本入口目录，包含构建、审计、验证、拟合和历史渲染脚本。 操作：进入该目录阅读 `README_zh.md` 或查看其中报告。

## 文件说明

### `.gitignore`

Git 忽略规则，避免提交缓存、渲染帧和环境文件。

操作方法：按文件类型阅读；修改前先确认是否被脚本或 USD 引用。

### `debug_camera_visibility.py`

Python 辅助脚本；从项目根目录运行，并使用 HYBRID_FINGER_SIM_ROOT 指向项目根。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `minimal_rtx_camera.kit`

Isaac/Kit 配置文件，用于特定相机或渲染 smoke test。

操作方法：随 Isaac/Kit 命令使用；当前不是主验证入口。

### `minimal_rtx_camera_test.py`

Python 辅助脚本；从项目根目录运行，并使用 HYBRID_FINGER_SIM_ROOT 指向项目根。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `render_pingpong_fall.py`

渲染/绘图历史脚本；当前交接原则下不要优先运行，避免生成大量图片或视频。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `results_min_test.txt`

纯文本日志或清单，记录 API、PhysX 输出、候选文件或历史说明。

操作方法：直接阅读或用 rg 搜索关键字。

### `rigid_pingpong_ball_test.py`

Python 辅助脚本；从项目根目录运行，并使用 HYBRID_FINGER_SIM_ROOT 指向项目根。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `smoke_test_gpu_dynamics.py`

Python 辅助脚本；从项目根目录运行，并使用 HYBRID_FINGER_SIM_ROOT 指向项目根。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `smoke_test_headless.py`

Python 辅助脚本；从项目根目录运行，并使用 HYBRID_FINGER_SIM_ROOT 指向项目根。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。

### `visualize_pingpong_fall_2d.py`

Python 辅助脚本；从项目根目录运行，并使用 HYBRID_FINGER_SIM_ROOT 指向项目根。

操作方法：从项目根目录运行，必要时先设置 HYBRID_FINGER_SIM_ROOT；完整硅胶/渲染脚本不要作为首个 smoke test。
