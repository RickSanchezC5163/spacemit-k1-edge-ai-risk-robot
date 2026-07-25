# Mac / Ubuntu 机械臂 MoveIt 交接说明 - 2026-07-25

## 交接目标

Mac 作为远程开发端，通过 SSH / VS Code Remote 连接原生 Ubuntu。ROS 2、RViz、MoveIt 和后续 Gazebo 全部运行在 Ubuntu；Mac 不承载 ROS 2 节点，也不跨主机运行 DDS 节点。

当前要完成的不是立即驱动真实机械臂，而是先建立真实舵机角度和 URDF 关节角之间可复现的映射，使 MoveIt 能以真实机械臂姿态为起点，对固定抓取点进行逆解、规划和离线轨迹审查。

## 本机本轮新增结论

1. 技术路线已从“为 LEFT/CENTER/RIGHT 手写整套角度”调整为：先标定 URDF 与真实机械臂的关节映射，再让 MoveIt 计算固定目标点的关节轨迹。
2. 第一阶段仍只验证 CENTER 单区域、单个泡沫物块和单个侧向放置区。
3. 四自由度机械臂不能保证任意六维末端位姿均有解。首轮以 TCP 的 XYZ 为主，固定夹爪俯仰或放宽姿态容差，并使用 `pre_grasp -> grasp -> lift -> transfer -> place -> retreat -> home` 分段路径。
4. `j1`-`j4` 属于 MoveIt `arm` group；夹爪继续作为离散 open/close 事件，不加入 MoveIt group。
5. 真实执行前必须建立以下映射：

```text
q_hardware[i] = sign[i] * q_urdf[i] + offset[i]
```

其中每个关节都必须确认零位偏移、正反方向、脉宽/编码器值到角度的换算和真实机械限位。

## 仓库当前实际状态

### 已具备

- ROS 2 MoveIt 配置：`sim/mechanical_arm_1_moveit_config/`
- ROS 2 机械臂描述：`sim/mechanical_arm_1_description/`
- MoveIt group：`arm`
- 规划关节：`j1`、`j2`、`j3`、`j4`
- TCP：`link4_tip_link`
- IK：KDL，搜索分辨率 `0.005`，超时 `0.05 s`，尝试 3 次
- 当前控制器：`fake_arm_controller`，接口语义为 `FollowJointTrajectory`
- 已有 RViz/fake-state 的 1000 个保守地面 TCP 目标验证记录

当前 `demo.launch.py` 内的 RViz 初始关节值为：

```yaml
j1: 0.415948
j2: -1.5708
j3: 1.8
j4: -0.636802
```

这些值只代表 2026-07-12 在 `joint_state_publisher_gui` 中使用的仿真初始姿态，不能直接认定为真实机械臂 home 的标定结果。

当前 `base_footprint -> base_link` 静态变换为：

```text
xyz = [-0.005, 0.0, 0.13] m
rpy = [0.0, 0.0, 0.0]
```

该变换也需要对照真实安装位置复核。

### 尚未具备

- 真实机械臂到 `/joint_states` 的持续状态发布
- 舵机脉宽/角度与 URDF 弧度的正式标定表
- `link4_tip_link` 到真实夹爪接触中心的 TCP 实测偏移
- `ros2_control` 硬件接口和真实 `joint_trajectory_controller`
- ROS 2 Gazebo 控制闭环
- MoveIt 在线实机执行证据

`assets/sw2urdf_raw/mechanical_arm_1/launch/gazebo.launch` 是 ROS 1 XML launch，依赖旧的 `gazebo_ros/empty_world.launch`、`spawn_model` 和 `rostopic`。它只能作为迁移素材，不能直接视为 ROS 2 Humble Gazebo 已经跑通。

## Ubuntu 首轮操作

### 1. 拉取代码并确认系统

```bash
git clone <private-repository-url> ~/edge-ai-robot-k1
cd ~/edge-ai-robot-k1
git checkout main
git pull --ff-only

lsb_release -a
echo "$ROS_DISTRO"
```

目标环境优先使用 Ubuntu 22.04 + ROS 2 Humble。若实际发行版不同，先记录版本，不要直接混装 ROS 包。

### 2. 安装依赖并编译仿真包

```bash
source /opt/ros/humble/setup.bash
cd ~/edge-ai-robot-k1

rosdep install --from-paths sim --ignore-src -r -y
colcon build --base-paths sim --symlink-install
source install/setup.bash
```

### 3. 只验证 URDF / RViz

```bash
ros2 launch mechanical_arm_1_description display.launch.py
```

检查：

- 网格模型是否完整显示
- `j1`-`j4` 滑块方向是否符合机械臂实际运动方向
- 每个关节是否在 URDF 限位内
- `link4_tip_link` 是否位于预期夹爪中心附近
- 关节运动时模型是否出现明显断裂、反向或轴线错误

### 4. 验证 MoveIt fake-state

关闭上一启动项后执行：

```bash
source /opt/ros/humble/setup.bash
source ~/edge-ai-robot-k1/install/setup.bash
ros2 launch mechanical_arm_1_moveit_config demo.launch.py attach_to_chassis:=false
```

首轮只要求：

- RViz 能显示 MotionPlanning
- Planning Group 能选择 `arm`
- 起始状态无越界
- 对一个保守 CENTER 预抓取位置能规划成功
- 轨迹只包含 `j1`-`j4`
- 不连接串口，不写入舵机，不启动底盘

## 真实关节标定记录模板

不要直接修改 URDF 来吸收所有硬件偏差。先把原始测量写入独立标定文件，确认后再决定哪些属于模型，哪些属于控制器偏移。

| 关节 | 硬件 home 值 | URDF home rad | sign | offset rad | 硬件最小值 | 硬件最大值 | 已复核 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| j1 | 待测 | 待定 | 待定 | 待定 | 待测 | 待测 | 否 |
| j2 | 待测 | 待定 | 待定 | 待定 | 待测 | 待测 | 否 |
| j3 | 待测 | 待定 | 待定 | 待定 | 待测 | 待测 | 否 |
| j4 | 待测 | 待定 | 待定 | 待定 | 待测 | 待测 | 否 |

建议至少采集 5 组姿态：home、基座左偏、基座右偏、保守前伸、保守抬升。每组都记录硬件原始值、换算角度、URDF 角度和模型/实物截图。单个 home 点只能求偏移，不能充分验证方向、比例和非线性。

## Gazebo 迁移边界

RViz + MoveIt fake-state 通过后，再单独迁移 Gazebo：

1. 将现有 URDF 转成 xacro，并补充需要的 collision、inertial 和 transmission/ros2_control 信息。
2. 增加 `gazebo_ros2_control` 或与所选 Gazebo 版本匹配的 `gz_ros2_control` 插件。
3. 配置 `joint_state_broadcaster` 和 `joint_trajectory_controller`。
4. 把 MoveIt 控制器从 `fake_arm_controller` 切换到仿真轨迹控制器。
5. 在 Gazebo 中只做无负载轨迹执行、限位和碰撞验证。

不要在同一次修改中同时迁移 Gazebo、接入真实串口并改 IK 参数，这会导致故障来源无法区分。

## Ubuntu 外设实测记录（2026-07-25）

本次实测机是 x86 Ubuntu 笔记本（Ubuntu 22.04.5 LTS、ROS 2 Humble），不是
SpacemiT K1。当前外设枚举和稳定设备名如下：

| 外设 | 原始设备 | 稳定设备名 / 视频节点 | 实测结果 |
| --- | --- | --- | --- |
| SYN6288 语音模块 | CH340，`bcdDevice=8134`，当前 `ttyUSB0` | `/dev/k1_syn6288` | 9600 bps 状态查询返回 `41 4f` |
| 总线舵机控制器 | CH340，`bcdDevice=0264`，当前 `ttyUSB1` | `/dev/arm_bus` | 普通用户可打开；未发送运动帧 |
| 机械臂 H65 USB 相机 | USB 路径 `2.1.2` | `/dev/video8` | 1280x720 MJPEG 抓帧成功，25 fps |
| Intel RealSense D435 | 序列号 `228523025019`，USB 路径 `2.1.4` | 深度 `/dev/video2`，彩色 `/dev/video6` | Z16 深度帧和彩色 YUYV 帧抓取成功 |

两个 CH340 没有唯一 USB 序列号，但 `bcdDevice` 不同。仓库中的
`config/udev/99-riscvcar-serial.rules` 已部署到 Ubuntu，后续代码只能使用
`/dev/arm_bus` 和 `/dev/k1_syn6288`，不要依赖会随枚举顺序变化的
`/dev/ttyUSB0`、`/dev/ttyUSB1`。

Ubuntu 已完成以下主机侧修复：

- 将 `ubuntu` 加入 `dialout` 和 `video` 组；
- 安装 `python3-serial`；
- mask `brltty.service` 和 `brltty-udev.service`，避免第二个 CH340 被误认作盲文设备后断开；
- 将 `configs/arm_safety_config.json` 的 Linux 端口改为 `/dev/arm_bus`。

当前 Ubuntu 尚未安装 ROS 2 的 `realsense2_camera` 包。D435 的 USB/V4L2 层正常，
但后续要发布 ROS 图像和深度话题时仍需安装并验证 Humble 对应的 RealSense ROS
驱动。

控制板协议是 fire-and-forget：现有 SDK 没有舵机位置、电流、温度或故障状态回读。
串口打开成功不代表舵机已上电或已到达目标。真实标定必须依靠受限小步动作、实物
观察和独立记录完成，不能从串口自动恢复当前关节角。

### Ubuntu 与 K1 环境边界

| 项目 | x86 Ubuntu 笔记本 | SpacemiT K1 |
| --- | --- | --- |
| 本轮是否实测 | 是 | 否 |
| 主要用途 | RViz、MoveIt、仿真、机械臂标定与外设联调 | 最终边缘部署、底盘与整机任务执行 |
| 机械臂串口 | `/dev/arm_bus` 已验证 | 尚未重新枚举；`port_riscv=/dev/ttyS1` 仅为占位值 |
| D435 | USB/V4L2 已验证，ROS 驱动未安装 | 使用 K1 独立的 librealsense/ROS 构建，不复用 Ubuntu 安装结果 |
| USB 相机 | H65 `/dev/video8` 已验证 | 节点编号需在 K1 上重新确认 |

因此，Ubuntu 上的 `/dev/video*` 编号、USB 物理路径、软件包安装状态和用户组修改
不能直接写成 K1 结论。将外设迁移回 K1 后，必须重新执行只读枚举，再决定 K1 的
udev 规则和 `port_riscv`；在确认前不得运行真实舵机写入。

## 明确禁止事项

- 未完成关节映射前，不把 MoveIt 轨迹直接发给真实机械臂。
- 不把 RViz/Gazebo 可达解释为真实机械臂可安全到达。
- 不允许目标无解后强行使用越界角度或未经检查的备用脉宽。
- 不允许把四自由度机械臂描述为能够任意满足完整六维位姿。
- 不在底盘未锁定、车体/相机/雷达碰撞体未复核时进行真实抓取。

## Mac 端下一步交付

1. 回传 Ubuntu 版本、ROS 版本和 `colcon build` 结果。
2. 保存 URDF 在 RViz 中的 home 姿态截图。
3. 保存 MoveIt CENTER 保守目标的规划截图和轨迹关节列表。
4. 若前三项通过，再创建独立的 ROS 2 Gazebo 迁移分支。
5. 在真实硬件接入前，先提交关节标定 JSON schema 和 5 组姿态记录格式。

## 相关材料

- `docs/mechanical_arm_mature_solution_research_20260725.md`
- `docs/mechanical_arm_moveit_tcp_reach_20260712.md`
- `docs/mechanical_arm_1_import_audit_20260711.md`
- `docs/arm_b2_b3_no_load_validation_20260630.md`
- `sim/mechanical_arm_1_description/urdf/mechanical_arm_1_visual.urdf`
- `sim/mechanical_arm_1_moveit_config/launch/demo.launch.py`
- `sim/mechanical_arm_1_moveit_config/config/kinematics.yaml`
- `sim/mechanical_arm_1_moveit_config/config/moveit_controllers.yaml`
- `tools/test_moveit_arm_multi_reach.py`
- `tools/generate_moveit_gripper_sim_pick_place_plan.py`
