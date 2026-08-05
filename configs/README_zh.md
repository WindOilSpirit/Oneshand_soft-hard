# 中文说明：configs

配置文件目录，包含材料参数、力矩协议和历史实验配置。

配置文件由脚本读取。修改材料或协议参数时应另存新配置，并在结果目录中记录对应配置来源。

## 操作方法

- 先阅读本目录中的 `final_report.md`、`final_summary.json` 或 `summary.json`，再决定是否重跑。
- 重跑实验时建议输出到新的结果目录，避免覆盖当前交接记录。
- 对 USD 文件只做打开和依赖检查；修改 USD 前先确认相对路径和引用关系。

## 文件说明

### `ball_indentation_calibration.yaml`

YAML 配置文件，定义实验参数、材料参数或协议字段。

操作方法：作为脚本输入配置读取；修改前复制新版本并记录差异。

### `bending_torque_with_silicone_surrogate_v1.yaml`

YAML 配置文件，定义实验参数、材料参数或协议字段。

操作方法：作为脚本输入配置读取；修改前复制新版本并记录差异。

### `bending_with_silicone_real_torque_v1.yaml`

YAML 配置文件，定义实验参数、材料参数或协议字段。

操作方法：作为脚本输入配置读取；修改前复制新版本并记录差异。

### `ecoflex0010_material_v1.yaml`

YAML 配置文件，定义实验参数、材料参数或协议字段。

操作方法：作为脚本输入配置读取；修改前复制新版本并记录差异。

### `rigid_bending_sim_v1.yaml`

YAML 配置文件，定义实验参数、材料参数或协议字段。

操作方法：作为脚本输入配置读取；修改前复制新版本并记录差异。

### `rigid_bending_torque_v1.yaml`

YAML 配置文件，定义实验参数、材料参数或协议字段。

操作方法：作为脚本输入配置读取；修改前复制新版本并记录差异。

### `silicone_hyperelastic_source.yaml`

YAML 配置文件，定义实验参数、材料参数或协议字段。

操作方法：作为脚本输入配置读取；修改前复制新版本并记录差异。

### `silicone_physx_candidate_set.yaml`

YAML 配置文件，定义实验参数、材料参数或协议字段。

操作方法：作为脚本输入配置读取；修改前复制新版本并记录差异。

### `silicone_physx_equivalent.yaml`

YAML 配置文件，定义实验参数、材料参数或协议字段。

操作方法：作为脚本输入配置读取；修改前复制新版本并记录差异。

### `silicone_physx_equivalent_corrected.yaml`

YAML 配置文件，定义实验参数、材料参数或协议字段。

操作方法：作为脚本输入配置读取；修改前复制新版本并记录差异。

### `torque_logging_fields.yaml`

YAML 配置文件，定义实验参数、材料参数或协议字段。

操作方法：作为脚本输入配置读取；修改前复制新版本并记录差异。

### `torque_measurement_protocol.yaml`

YAML 配置文件，定义实验参数、材料参数或协议字段。

操作方法：作为脚本输入配置读取；修改前复制新版本并记录差异。
