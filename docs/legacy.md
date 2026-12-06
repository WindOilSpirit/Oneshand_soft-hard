# 旧实验迁移笔记

本分支从上游 `2cf6106` 建立。历史脚本、场景探针及原始结果可以通过该提交查阅。当前工作树保留 SolidWorks 源件、装配文件和全部 `soft_hard*.usd` 手指资产，共八个 USD。已用 OpenUSD 打开这八个资产，确认引用齐全。旧资产保留各自的坐标系和量纲，以便后续重新核对。

| 旧实验记录 | 可复用的经验 |
| --- | --- |
| `results/validated/unit_timing_v4/final_report.md` | 毫米场景与米场景须分别核对质量、惯量、刚度及力矩的单位。旧约 29.75 N·m 数值存在单位和步进不一致，不能用作物理基准。实物 CAD 的重叠网格在启用碰撞前应核对实际作用的碰撞体。 |
| `results/validated/runtime_validation_v5e_exact_steps/final_report.md` | 旧方案一次应用更新平均触发 8.4 个物理步。后续显式执行 10 步并核对时间进展为 0.02 s。新运行器明确区分物理、控制和视频采样。 |
| `results/validated/runtime_validation_v5h_official_coupon_rebuild/final_report.md` | 官方 helper 重建的软体样片在一个最小碰撞工况产生了接触响应。该记录覆盖的是样片与方盒，完整手指的硅胶包覆、耦合接触和力矩读数仍未通过验证。 |
| `results/validated/runtime_validation_v5m/final_report.md` | 无接触移动副的轴向自由运动和驱动跟踪已验证。新任务仍需独立验证接触垫受载压缩、卸载回位及反力读取。 |
| `handoff/FAILED_AND_INVALID_RESULTS.md` | 旧刚性回退、仅视觉修正和存在物理错位的渲染结果只适合诊断。新记录将物理轨迹和由该轨迹生成的回放关联起来。 |

旧项目的完整树可通过 `git ls-tree -r 2cf6106` 检索。部署包只包含当前任务、保留的手指资产和复核所需的工具。
