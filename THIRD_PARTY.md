# Third-Party Notices

本工程包含或依赖以下第三方内容。公开发布/再分发时请保留对应版权与许可证。

## Unitree R1-7A SDK

- 作者/版权：HangZhou YuShu TECHNOLOGY CO.,LTD.（Unitree Robotics）
- 许可证：BSD 3-Clause
- 仓库：https://github.com/unitreerobotics/r1-7a_sdk
- 本工程使用其 `r1-dex-1` 分支的 `ArmMotorBus` 源码与 `libmotor_controller` 预编译库；本仓库**不包含**该 SDK，构建时需要用户自行 clone。

## Unitree Dex1-1 Service / Dex1-1 模型

- 作者/版权：HangZhou YuShu TECHNOLOGY CO.,LTD.（Unitree Robotics）
- 许可证：BSD 3-Clause
- 仓库：https://github.com/unitreerobotics/dex1_1_service
- `src/r1_arm/meshes/Dex1_*.STL`、`dex1_col_*.stl` 来自 Unitree Dex1-1 夹爪模型；如再分发，请保留 Unitree 的版权与 BSD-3-Clause 声明。

## MoveIt2

- 许可证：BSD 3-Clause
- 仓库：https://github.com/ros-planning/moveit2
- `src/r1_arm_moveit_config` 中的配置和 launch 文件由 MoveIt Setup Assistant 生成/修改。

## ROS2 Humble

- 许可证：Apache-2.0
- 文档：https://docs.ros.org/en/humble/

---

如果你认为本仓库中的某个文件不应被再分发，请提交 issue 或联系维护者，我们会尽快处理。
