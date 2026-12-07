# 资产

- [hybrid_finger](hybrid_finger) 保存原始完整手指的 CAD 和 USD。
- [single_joint/solidworks_hemisphere](single_joint/solidworks_hemisphere) 保存正式双半球机构的 SolidWorks 装配和可编辑零件。
- [single_joint/hemisphere-cad.json](single_joint/hemisphere-cad.json) 保存双半球实验所用三角网格、组件变换和单位密度质量积分。Isaac Sim 可直接使用此文件生成实验场景。
- [oneshand 数据目录](../src/oneshand/data) 保存正式实验配置和用于检查早期运行流程的球–平面 USD。

更新 CAD 后，可在安装 SolidWorks 2025 的 Windows 环境中从仓库根目录导出到一个新文件。检查组件引用和尺寸后，再更新实验使用的导出资产。

```powershell
py -m pip install pywin32
py tools/export_hemisphere_cad.py assets/single_joint/solidworks_hemisphere/Single_Joint_Hemisphere.SLDASM hemisphere-cad-new.json
```
