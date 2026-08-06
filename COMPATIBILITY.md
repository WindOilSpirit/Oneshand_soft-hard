# Compatibility

## 当前项目最初开发环境

Isaac Sim:

```text
isaacsim==6.0.1.0
isaacsim-app==6.0.1.0
isaacsim-kernel==6.0.1.0
isaacsim-core==6.0.1.0
isaacsim-gui==6.0.1.0
isaacsim.__version__= <not set>
```

Python:

```text
Python 3.12.3
```

CUDA:

```text
Recorded nvidia-smi: CUDA Version 13.2
```

GPU:

```text
NVIDIA GeForce RTX 4080, 32760 MiB, driver 595.71.05
```

目标机器 Isaac Sim 版本未知，因此本项目迁移后必须先做环境检查和 smoke test，不能假设 API 行为完全一致。

## 强相关版本依赖

- deformable API
- OmniPhysicsDeformableBodyAPI
- Warp tensor API
- Articulation API
- SimulationManager API
- PhysX schema

## 可能产生不兼容的位置

1. Deformable schema 变化：`PhysxBaseDeformableBodyAPI`、deformable material 属性和 TetMesh 相关 schema 在不同 Isaac Sim 版本可能变动。
2. Physics API 变化：`SimulationManager.setup_simulation()`、`SimulationManager.step()`、`PhysxScene` 等接口可能改变参数或行为。
3. Tensor backend 变化：`omni.physics.tensors`、Warp tensor view、articulation tensor view 的创建和有效性检查可能不同。
4. Material property 变化：`youngs_modulus`、`poissons_ratio`、`elasticityDamping`、`settlingDamping` 等属性名或有效范围可能调整。
5. USD schema 变化：USD/PhysX schema 注册、applied API schema 名称、reference/payload 解析方式可能不同。

## 迁移策略

本次迁移整理不修改物理参数、不修改 USD 结构、不修复版本兼容问题。目标机器上如出现兼容错误，应先记录 Isaac Sim 版本、Python 版本、报错堆栈和失败脚本，再单独创建适配分支处理。
