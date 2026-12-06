# OnesHand 单关节实验库

这个库提供可复用的单轮机器人任务执行流程。首个任务是动态法向接触力跟踪，当前范围包括机构建模、脚本控制、逐物理步记录、实时达标检测、独立指标计算和离线视频回放。任务与运行器之间预留了强化学习接口。

| 组别 | 机构 | 策略可见观测 |
| --- | --- | --- |
| R | 单转动关节，球形接触垫固定在指节上 | 关节角、关节角速度、目标力 |
| S0 | 相同主动关节，接触垫由被动移动副连接 | 关节角、关节角速度、目标力 |
| S1 | 与 S0 使用同一份机构资产和参数 | S0 的观测加接触垫压缩位移 |

原始 CAD 和完整手指 USD 保存在 [assets/hybrid_finger](assets/hybrid_finger)。实验使用另建的 [R 与 S 简化资产](src/oneshand/data)。两种简化机构共享刚体几何、质量和关节指令限制。活动关节接受 N·m 力矩指令，被动移动副由 USD 的零目标弹簧阻尼驱动。首版使用 SI、无重力和无摩擦接触。模型参数用于预实验搭建，需通过云端动力学和后续真机标定确定研究用值。

## 本机运行

需要 Python 3.10 或以上。生成视频另需 PATH 中可用的 FFmpeg（含 libx264）。

```sh
python -m pip install -e ".[replay]"
python -m unittest discover -s tests -v
oneshand run --backend analytic --group R --seed 0 --output runs/R.jsonl
oneshand run --backend analytic --group S0 --seed 0 --output runs/S0.jsonl
oneshand run --backend analytic --group S1 --seed 0 --output runs/S1.jsonl
oneshand metrics runs/S1.jsonl --metric rmse_n --metric success
oneshand replay runs/S1.jsonl --output runs/S1.mp4
```

`analytic` 是验证代码流程的平面集总模型。它不加载 PhysX 求解器，其结果仅用于检查流程与数据边界。视频根据记录的机构状态和力轨迹绘制，可离线生成。每次运行选择一个新的输出文件，避免覆盖实验记录。使用 `--gap-m` 可显式给定平面间隙，使用 `--task-config` 可传入修改后的完整任务 JSON。

## 云端 Isaac Sim

云端以旧仓库使用过的 **Isaac Sim 6.0.1** 为适配目标。使用该环境的 Python 从仓库根目录执行。NVIDIA 的安装方式取决于云端镜像，已有运行时可直接安装本项目。

```sh
# 在 Isaac Sim 的 Python 环境中
python -m pip install -e .
python -m oneshand.cli run --backend isaac --group R --controller zero --gap-m 0.012 --output runs/cloud-R-zero.jsonl
python -m oneshand.cli run --backend isaac --group R --controller sweep --gap-m 0.012 --output runs/cloud-R-sweep.jsonl
python -m oneshand.cli run --backend isaac --group S0 --controller sweep --gap-m 0.012 --output runs/cloud-S0-sweep.jsonl
python tools/check_contact.py runs/cloud-R-zero.jsonl runs/cloud-R-sweep.jsonl runs/cloud-S0-sweep.jsonl
```

通过开环核验后，分别用 `--controller reference` 运行 R、S0、S1。先使用相同的间隙和种子，再增加测试工况。适配器启动 headless Kit，通过 USD 建机构和固定接触平面，读关节状态，并按 pad–plate 配对读取接触力。测力使用实际物理步长换算冲量并投影到世界 +Z。项目已在本机验证 USD 打开和引用解析，Isaac 运行、接触测力和原生动力学尚待云端验证。[Isaac Sim 6.0 Core Prims API](https://docs.isaacsim.omniverse.nvidia.com/6.0.0/py/source/deprecated/isaacsim.core.prims/docs/index.html)

## 框架接口

- [core.py](src/oneshand/core.py) 定义仿真、任务和控制器接口。新机器人提供 `reset`、`tick` 和带单位、模式、限位的动作通道即可。新任务定义观测、目标、奖励、实时判定和回合结束结果。运行器无需感知 USD、接触体或具体观测字段。
- `Environment.reset(seed, scenario)` 返回初始观测。`step(action)` 返回下一观测、奖励、终止及截断标志。控制器可在每个控制步提交全部或部分动作，未提交的通道保持上一次生效指令。首步之前使用通道默认值。
- [recording.py](src/oneshand/recording.py) 支持流式 JSONL 和按名称选择的独立指标。新任务可以注册自己的指标映射，调用同一评测函数。内置 CLI 暴露当前单关节任务。
- 奖励和评测通过任务的真值通道读取数据。后续在线 RL 使用 `reset/step` 自行采样，数据训练可读取记录中的观测与动作。当前尚未接入训练器。

首版默认物理 480 Hz、控制 60 Hz，每条控制指令作用于最多 8 个物理子步。记录含生效配置、资产哈希、初态、请求与施加指令、逐物理步真值与事件、控制更新后的奖励，以及回合结论。成功判定要求结束前连续保持在容差带内。RMSE 与最大正超调从配置的评测起点计算，稳定时间按最后一次目标变化结束后的持续入带时间计算。成功和安全终止单独保留，稳定时间无法确定时输出 `null`。

旧仓库的工作结论和资产使用边界见 [迁移笔记](docs/legacy.md)。
