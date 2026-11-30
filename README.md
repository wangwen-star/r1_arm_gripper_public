# R1-7A + Dex1 内走线夹爪 MoveIt2 控制

基于 ROS2 Humble + MoveIt2 + ros2_control 的 R1-7A 七轴机械臂控制工程，支持**内走线 Dex1-1 夹爪**（夹爪与机械臂共用同一根 485 总线）。

> ⚠️ **安全警告**
> - 机械臂是真实设备，会运动。调试时必须可靠支撑机械臂、清空运动范围、准备随时断电。
> - **不要使用宇树官方的 standalone `dex1_1_service`**。它会扫描所有 `/dev/ttyUSB*` 并对 motor ID 0/1 发命令；R1-7A 的 J1/J2 正是 ID 0/1，会导致机械臂疯转。
> - 内走线夹爪必须使用官方 `r1-7a_sdk` 的 **`r1-dex-1`** 分支：8 关节 SDK（7 臂 + 夹爪 ID 7）。
> - 首次运行前先读第 6 节的安全步骤。

---

## 1. 硬件架构

```
PC
 └─ /dev/ttyR1  (FTDI FT232H, 0403:6014, 6 Mbps)
      └─ 机械臂底座 485
           └─ 臂内部 4 线
                ├─ 臂关节 J1~J7   motor ID 0~6
                └─ 夹爪电机       motor ID 7  (M4010, Unitree HG 协议)
```

| 项目 | 值 |
|---|---|
| 串口 | `/dev/ttyR1`（建议用 udev 固定） |
| 波特率 | 6000000 |
| 臂关节 | J1~J7，motor ID 0~6 |
| 夹爪 | Dex1-1，motor ID 7，M4010 |
| 夹爪闭合 | `q7 ≈ 0.004 m` |
| 夹爪全开 | `q7 ≈ 0.047 m` |
| 夹爪增益 | `kp = 5.0`，`kd = 0.05` |

### udev 规则（可选）

```bash
# /etc/udev/rules.d/99-r1-arm.rules
SUBSYSTEM=="tty", ATTRS{idVendor}=="0403", ATTRS{idProduct}=="6014", MODE="0666", SYMLINK+="ttyR1"
```

```bash
sudo udevadm control --reload-rules && sudo udevadm trigger
```

---

## 2. 软件架构

```
MoveIt2
 ├─ arm 组      (J1~J7)          → joint_trajectory_controller ─┐
 └─ gripper 组  (dex1_gripper_joint) → gripper_controller ──────┤
                                                                 ▼
                                               r1_arm_hardware (r1_arm_hardware/R1ArmHardware)
                                                                 │ /dev/ttyR1, 6 Mbps
                                                                 ▼
                                      臂 J1~J7 (ID 0~6) + 夹爪 (ID 7, M4010)
```

- 硬件插件基于官方 8 关节 `ArmMotorBus`，一个进程同时驱动臂和夹爪。
- 夹爪在 URDF 中是 `dex1_gripper_joint`（prismatic，范围 `0.004~0.047 m`），两个手指用 `mimic` 跟随。
- 重力补偿用 URDF + KDL 计算 G(q)，夹爪质量 0.55 kg 作为末端固定负载。
- MoveIt 中 `arm` 和 `gripper` 是两个独立规划组；RViz 里切换 Planning Group 分别控制。

---

## 3. 依赖

- Ubuntu 22.04
- ROS2 Humble
- MoveIt2
- 官方 R1-7A 内走线 SDK：

  ```bash
  git clone -b r1-dex-1 https://github.com/unitreerobotics/r1-7a_sdk.git ~/r1_arm_internal_sdk
  cd ~/r1_arm_internal_sdk
  ./build.sh x86        # aarch64 用 ./build.sh arm64
  ```

- 依赖安装（ROS2 Humble）：

  ```bash
  sudo apt install ros-humble-moveit ros-humble-controller-manager \
    ros-humble-joint-trajectory-controller ros-humble-joint-state-broadcaster \
    ros-humble-kdl-parser ros-humble-orocos-kdl-vendor
  ```

---

## 4. 编译

```bash
# 1) 指定官方内走线 SDK 路径（r1_arm_hardware/CMakeLists.txt 会读取）
export R1_SDK_ROOT=$HOME/r1_arm_internal_sdk

# 2) 编译本工程
cd ~/r1_arm_gripper_public       # 本仓库根目录
colcon build --symlink-install

# 3) 加载环境
source install/setup.bash
```

> `r1_arm_hardware` 链接 `$R1_SDK_ROOT/thirdparty/motor_controller/lib/<arch>/libmotor_controller.so`，安装后的插件 RPATH 也指向该路径；编译后不要移动/删除 SDK 目录。

---

## 5. 标定（重要）

本仓库自带一份作者机械臂的标定文件作为示例：

- `src/r1_arm/config/joint_calib_right.txt`
- `src/r1_arm/config/joint_calib_left.txt`

格式：

```
# joint dir scale offset
0 -1.0 1.0 -2.721
...
7  1.0 0.00816326 0.0
```

`urdf = dir * scale * motor + offset`。第 8 行是夹爪，`scale` 把电机行程映射到米。

**换一台臂必须重新标定**，不能直接套用作者的 offset；否则启用的位姿、限位和 RViz 镜像都会错。参考官方 SDK 的 `calibrate_joints` / `config/joint_calib_*.txt` 流程。标定文件在 `src/r1_arm/config/`，重新编译后生效。

---

## 6. 运行

### 6.1 低层安全测试（不经过 ROS）

前提：机械臂支撑好、48V 上电、串口没有其他进程占用。

```bash
fuser -v /dev/ttyR1     # 没有输出 = 空闲

cd $R1_SDK_ROOT/bin

# 零力矩读数：8 个关节反馈；j7 为夹爪行程
./test_arm_lowlevel --zero-torque -r --port /dev/ttyR1 --baud 6000000

# 低层 FOC 保持：臂会因自重有约 0.18 rad 下垂，手放旁边
./test_arm_lowlevel --foc -r --port /dev/ttyR1 --baud 6000000 --kp 60 --kd 0.5
```

`--zero-torque` 不保持姿态，必须支撑；Ctrl-C 退出会先发 stop。

### 6.2 Mock / RViz（不碰真机）

```bash
source /opt/ros/humble/setup.bash
source ~/r1_arm_gripper_public/install/setup.bash
ros2 launch r1_arm_moveit_config demo.launch.py
```

RViz 里：

1. Planning Group 选 `gripper`；
2. Goal State 选 `closed` / `half` / `open`；
3. Plan & Execute，观察手指开合；
4. 切回 `arm`，确认 7 关节规划正常。

### 6.3 真机

```bash
source /opt/ros/humble/setup.bash
source ~/r1_arm_gripper_public/install/setup.bash
ros2 launch r1_arm_moveit_config demo_hardware.launch.py
```

终端重点看：

1. 串口打开、PROBE 捕获 8 个关节；
2. ENABLE 增益爬升、不触发漂移 FAULT；
3. READY 后 1 Hz 重力日志：

   ```
   重力补偿开启: q=[...] G=[...] tau_est=[...]
   ```

   `G` 与 `tau_est` 应同号、量级接近；J2 约 11 Nm。

4. `gripper_controller` 成功 activate。

RViz 操作：

- Planning Group 切到 `gripper`；
- 先选 `half`，Plan & Execute，观察小步动作；
- 正常后再试 `closed` / `open`；
- 夹爪正常后切回 `arm`，用 0.05 速度缩放做小步轨迹。

### 6.4 异常处理

- `fuser -v /dev/ttyR1` 确认没有被别的程序占用；
- 清故障服务：

  ```bash
  ros2 service call /r1_arm_hardware/clear_faults std_srvs/srv/Trigger {}
  ```

- PROBE 无反馈：检查 48V、串口、适配器、内走线插头；
- ENABLE 漂移 FAULT：确认臂是否被人为拨动，再考虑调 `enable_drift_max`；
- 不要同时运行 standalone `dex1_1_service`；不要用旧 7 关节工程启真机。

---

## 7. 关键参数

在 `src/r1_arm/urdf/r1_arm_with_hardware.xacro`：

| 参数 | 说明 |
|---|---|
| `serial_port` | 默认 `/dev/ttyR1` |
| `baud_rate` | `6000000` |
| `calib_path` | `$(find r1_arm)/config/joint_calib_right.txt` |
| `kp` / `kd` | 臂关节增益，默认 `60 / 2.0` |
| `gripper_kp` / `gripper_kd` | 夹爪 `5.0 / 0.05` |
| `gravity_comp_enable` | 重力前馈开关 |
| `gravity_tip_link` | `dex1_base_link`（夹爪质量集中于此） |
| `limit_lower` / `limit_upper` | 8 个关节，最后一项是夹爪 `0.004~0.047` |
| `enable_ramp_start_frac` | 使能起步增益比例，默认 `0.5` |
| `enable_drift_max` | ENABLE 漂移保护阈值，默认 `0.8 rad` |

---

## 8. 已知限制

- `arm` 和 `gripper` 是两个独立规划组；目前是“先动臂/先夹爪”的顺序执行，不是严格同步的“边动边夹”轨迹。
- 夹爪质量按 0.55 kg、质心按模型估算；换夹爪/加工件后需要更新 URDF 惯性参数并重新核对重力日志。
- 带夹爪后 J2 静态重力矩约 11 Nm，长时间悬停需关注电机温度。
- 夹爪行程以作者机械臂实测为准；不同机械臂/夹爪需要重新确认端点和方向。

---

## 9. 许可证与第三方

- 本工程代码：Apache-2.0（见 `LICENSE`）。
- `r1_arm_moveit_config` 中 MoveIt Setup Assistant 生成的配置：BSD-3-Clause。
- 宇树 R1-7A SDK、Dex1-1 模型/网格：BSD-3-Clause，版权归 HangZhou YuShu TECHNOLOGY CO.,LTD.（Unitree Robotics）。详见 `THIRD_PARTY.md`。

---

## 10. 致谢

- [Unitree R1-7A SDK](https://github.com/unitreerobotics/r1-7a_sdk)
- [Unitree Dex1-1 Service](https://github.com/unitreerobotics/dex1_1_service)
- [MoveIt2](https://moveit.ros.org/)
- [ROS2 Humble](https://docs.ros.org/en/humble/)
