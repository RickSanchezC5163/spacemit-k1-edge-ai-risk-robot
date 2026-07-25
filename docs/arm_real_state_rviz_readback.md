# 机械臂真实状态回传到 RViz

## 协议依据与适用硬件

本项目安装的控制板使用 `55 55` 帧头和 `0..1000` 位置值，与 Hiwonder xArm AI
官方协议一致。USB-TTL 串口使用 `9600 8N1`；控制板 Micro-USB 枚举为
`0483:5750` USB-HID，HID report ID 后承载相同的控制器帧。官方文档定义：

- `0x15 CMD_MULT_SERVO_POS_READ`：读取多个舵机位置；
- `0x14 CMD_MULT_SERVO_UNLOAD`：关闭多个舵机力矩，允许手动移动；
- `0x03 CMD_SERVO_MOVE`：舵机运动命令，本状态桥没有实现该命令。

亚博 YB-SD15 的 `115200`、`FF FF` 直连舵机协议不适用于当前控制板，不能混用。

官方参考：

- https://github.com/Hiwonder-docs/xArm-AI/blob/main/source/docs/7.Serial_Communication_Course.md
- https://github.com/YahboomTechnology/YB-SD15MBus-servo

## 安全边界

默认命令只发送 `0x15` 位置查询，不发送运动或卸力命令。机械臂有保持力时不要强行
手掰。需要手动摆姿态时，先用手托住各连杆，再显式执行卸力模式。卸力后机械臂会
受重力下落，尤其注意雷达、D435、车体和线束。

当前 `j4` 只有一个实测角度锚点，因此 RViz 中先固定为已验证 home 角
`-0.636802 rad`，原始 ID4 脉冲仍发布在 `/arm_bus/raw_feedback`。在补录 j4 第二个
无干涉角度锚点前，不用它验证动态方向。夹爪 ID5 尚未加入 URDF，也只发布原始脉冲。

2026-07-26 通过 USB-HID `0x15` 实读并由现场确认的 home 为：

```text
#1 P498 #2 P717 #3 P564 #4 P248 #5 P484
```

同日手动小幅运动与 RViz 对照确认增量方向：`j1=-1`、`j2=+1`、`j3=-1`。

## Ubuntu 单次读取

```bash
cd ~/Documents/GitHub/spacemit-k1-edge-ai-risk-robot
source /opt/ros/humble/setup.bash
python3 tools/run_arm_bus_servo_state_bridge.py --once
```

正常回包会打印 ID1..ID5 原始位置、映射后的 `j1..j4` 弧度和收发十六进制帧。
如果超时，先检查：

```bash
ls -l /dev/arm_bus
fuser -v /dev/arm_bus
groups
```

程序默认 `--port auto`：优先 `/dev/arm_bus`，串口转接线不在时自动选择
`/dev/arm_hid` 或匹配的 `hidraw`。不要改成 `/dev/ttyUSB0`，它是语音模块。

## RViz 实时显示

终端 1 启动 MoveIt/RViz，并关闭 GUI 状态发布者：

```bash
cd ~/Documents/GitHub/spacemit-k1-edge-ai-risk-robot
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch mechanical_arm_1_moveit_config demo.launch.py \
  attach_to_chassis:=false use_joint_state_gui:=false
```

终端 2 启动真实状态桥：

```bash
cd ~/Documents/GitHub/spacemit-k1-edge-ai-risk-robot
source /opt/ros/humble/setup.bash
python3 tools/run_arm_bus_servo_state_bridge.py --rate 8
```

确认只有状态桥发布 `/joint_states`：

```bash
ros2 topic info /joint_states --verbose
ros2 topic hz /joint_states
ros2 topic echo /arm_bus/raw_feedback --once
```

## 托住后卸力并手动验证

必须先用手托住机械臂，再运行：

```bash
python3 tools/run_arm_bus_servo_state_bridge.py \
  --rate 8 \
  --unload-on-start \
  --confirm-unload I_AM_SUPPORTING_THE_ARM
```

按 `j1 -> j2 -> j3` 每次只缓慢移动一个关节，观察 RViz 是否同方向、幅度是否合理，
并记录 `/arm_bus/raw_feedback`。任何关节方向相反、模型穿模、脉冲突跳或串口连续超时，
立即停止手动移动。该步骤只验证读回映射，不授权 MoveIt 向实机发送轨迹。
