# OnesHand 单关节实验库

这个库提供可复用的单轮机器人任务流程，包括动作接口、状态观测、逐物理步记录、实时判定和离线评测。正式仿真使用双半球接触机构，在 Isaac Sim 中比较刚性与线弹性柔性指尖的动态法向力跟踪。

| 组别 | 机构 | 策略可见观测 |
| --- | --- | --- |
| R | PLA 指尖固定在刚性指节上 | 关节角、关节角速度、目标力 |
| S0 | Ecoflex 00-10 指尖具有一个等效压缩自由度 | 同 R |
| S1 | 与 S0 使用同一机构和物理参数 | 在 S0 的观测上增加指尖压缩位移 |

参考控制器使用目标力前馈和关节速度阻尼，接触力由仿真单独记录。S0 和 S1 的参考控制器使用相同计算，柔性观测的增量价值须用能够利用该观测的控制器进行对照。当前框架提供在线采样接口，强化学习训练器尚待接入。

## 双半球实验

从 [SolidWorks 装配](assets/single_joint/solidworks_hemisphere/Single_Joint_Hemisphere.SLDASM) 导出的 [几何和质量积分](assets/single_joint/hemisphere-cad.json) 用于构建 USD、质量和惯量。正式工况开启重力，主动关节从水平静态平衡位置起步，两半球间隙为 1 mm。扭簧刚度为 0.10417 N·m/rad，阻尼暂定 0.0025 N·m·s/rad，两组分别按自身重力矩设置无载角和预紧力矩。刚性部件采用实心 PLA 的名义密度 1240 kg/m³，柔性指尖的线弹性刚度为 500.72 N/m，阻尼暂定 8 N·s/m。名义密度、弹簧和阻尼仍需实物标定。 [机械配置](src/oneshand/data/hemisphere_experiment.json) · [Ecoflex 参数](src/oneshand/data/ecoflex_00_10.json)

使用已安装 **Isaac Sim 6.0.1** 的 Python，从仓库根目录执行。建议先完成零力矩检查，再运行正弦跟踪。

```sh
python -m pip install -e ".[replay]"
cad=assets/single_joint/hemisphere-cad.json

for group in R S0; do
  python tools/record_hemisphere.py "$group" "$cad" "runs/zero-$group" \
    --controller zero --duration-s 10 --no-video
  python tools/record_hemisphere.py "$group" "$cad" "runs/sine/$group" \
    --target-profile sine
done

python -m oneshand.cli metrics runs/sine/S0/episode.jsonl
ffmpeg -framerate 24 -i runs/sine/R/frames/%05d.png \
  -framerate 24 -i runs/sine/S0/frames/%05d.png \
  -filter_complex hstack -pix_fmt yuv420p -c:v libx264 runs/sine/comparison.mp4

python -m pip install -e ".[plots]"
python tools/plot_force_time_panels.py runs/sine
```

每次选择新的输出目录。输出包含 `episode.jsonl`、`metrics.json` 和 USD 场景。启用录制时还会保存带仿真步号索引的 RTX 相机帧。`--no-video` 仅跳过相机和录制。场景文件包含机构、碰撞和质量属性，运行器根据配置在每个物理步施加被动扭簧力矩。

[正弦任务配置](src/oneshand/data/force_tracking_sine.json) 采用 480 Hz 物理步和 60 Hz 控制步，前 1 秒平滑建立接触，之后以 0.5 Hz 在 0.4–1.0 N 之间跟踪 5 个完整周期。评估段要求至少 95% 的物理步保持接触且误差在 ±0.15 N 内。初次云端验证中，两组均达标，R 和 S0 的 RMSE 分别为 0.010 N 和 0.079 N。零主动驱动力矩测试中，两组 10 秒内保持约 1 mm 间隙，接触力为零。这些是单次仿真结果。

重新导出 CAD 需要 Windows、SolidWorks 2025 和 `pywin32`。导出以保存后的装配为输入，保留部件变换和单位密度下的质量积分。 [资产说明与导出命令](assets/README_zh.md)

## 本机流程检查

使用 Python 3.10 或以上。解析后端和早期球–平面 USD 用于检查框架接口与数据边界。

```sh
python -m pip install -e .
python -m unittest discover -s tests -v
oneshand run --backend analytic --group R --output runs/analytic-R.jsonl
oneshand metrics runs/analytic-R.jsonl
```

## 框架接口

- [core.py](src/oneshand/core.py) 定义仿真、任务和控制器协议。机器人实现 `reset`、`tick` 和带单位与限值的动作通道。任务定义观测、目标、奖励、达标与终止。
- `Environment.reset(seed, scenario)` 返回初始观测，`step(action)` 返回下一观测、奖励、终止和截断标志。未提交的动作通道保持上一条生效指令。
- [recording.py](src/oneshand/recording.py) 提供流式 JSONL 和按名称选择的离线指标。奖励和评测可访问仿真真值，策略只接收任务配置允许的观测。

原始完整手指资产保存在 [assets/hybrid_finger](assets/hybrid_finger)。参考项目的经验和保留资产见 [迁移笔记](docs/legacy.md)。
