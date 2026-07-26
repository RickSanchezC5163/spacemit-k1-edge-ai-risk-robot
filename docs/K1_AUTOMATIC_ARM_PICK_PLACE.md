# K1 自动夹取与路边放置部署

该入口执行已经在 Ubuntu 真机连续验证的闭环：稳定识别物块、MoveIt 规划、张开夹爪、接近并夹紧、抬升、J1 转向路边、放置、退回 Home，并等待下一个物块位置。

## K1 前置条件

- ROS2 Humble 与 MoveIt 已安装。
- 仓库已完成 `colcon build`，存在 `install/setup.bash`。
- D435/识别节点持续发布 `geometry_msgs/PointStamped` 到 `/detected_block/point`。
- 总线舵机控制器可访问，推荐 udev 名称 `/dev/arm_hid`。
- 底盘已经停止，机械臂起始姿态为已标定 Home，夹取区域内没有人员或硬障碍。

## 部署与启动

```bash
cd ~/edge-ai-robot-k1
git pull --ff-only
chmod +x tools/start_k1_automatic_arm_pick_place.sh

# 只检查环境，不运动机械臂
tools/start_k1_automatic_arm_pick_place.sh --check-only

# 检查通过后启动连续自动任务
tools/start_k1_automatic_arm_pick_place.sh
```

K1 的设备名不同时显式覆盖：

```bash
ARM_PORT=/dev/ttyUSB0 tools/start_k1_automatic_arm_pick_place.sh --check-only
ARM_PORT=/dev/ttyUSB0 tools/start_k1_automatic_arm_pick_place.sh
```

## 固化参数

- MoveIt 轨迹点：48。
- 指令间隔：250 ms；舵机段时长：500 ms。
- 指令速率守护：不超过 120 pulse/s。
- J3 物理范围：0-1000 pulse；超出目标投影到硬件边界。
- 路边放置 J1：650 pulse。
- 夹爪以真机反馈到的持物脉冲继续搬运，不强制压到理论闭合值。

每轮结果写入 `outputs/k1_automatic_arm_pick_place/`。状态必须为 `pick_place_verified_returned_home` 才算成功；任何 Home、轨迹、速率或反馈检查失败都会停止该轮。

## 接入 57 步任务

57 步任务不再启动第二套 D435/YOLO。现有风险识别进程把当前 detection 的
`camera_point_xyz_m` 写入 `alarm_state.json`，
`publish_k1_arm_target_from_risk_state.py` 使用已标定的 D435 到机械臂坐标关系发布
`/detected_block/point`，再由 `run_k1_real_arm_handoff.py` 执行单轮动作。

交接器会持续检查控制器 HTTP 状态中的 `motion.state`、里程计新鲜度、线速度和
角速度；机械臂设备节点消失或重新枚举时立即终止后续指令。正常动作完成后还必须
满足物块连续两帧消失，或相对原位置移动至少 `5 cm`，才允许 57 步从第 28 步继续。

`--no-feedback-bridge` 用于交接模式，防止自动任务结束后遗留串口轮询进程。连续
独立测试仍保留默认反馈桥行为。
