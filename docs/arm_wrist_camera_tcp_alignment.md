# 腕部相机物块追踪与夹爪偏移标定

## 核心关系

相机光轴中心不等于夹爪 TCP。不能把物块一律追到视频中心，而应在固定观察姿态和固定作业平面下，标定物块被夹爪正确对准时的目标像素 `(u_tcp, v_tcp)`。

这个二维目标点只在以下条件不变时有效：

- 腕部相机安装位置不变；
- 机械臂处于同一个观察姿态；
- 摄像头分辨率不变；
- 物块所在平面和抓取高度近似不变。

距离或作业平面变化较大时，像素偏移不是常数，需要进一步做相机内参、手眼外参和 TCP 三维标定。

## 第一阶段：目标像素标定

1. 底盘停止，机械臂保持配置中的固定观察姿态，夹爪张开。
2. 人工把一个能够稳定识别为 `blockage` 的物块放到理想抓取点。
3. 启动标定工具，确认画面中只有一个目标。
4. 按空格开始采集 20 帧。采集稳定后按 Enter 保存。

```bash
cd ~/Documents/GitHub/spacemit-k1-edge-ai-risk-robot
python3 tools/calibrate_arm_wrist_tcp_pixel.py --write-config
```

绿色目标点不是图像中心，而是当前安装关系下夹爪应对准的像素位置。标定结果同时写入：

- `configs/arm_wrist_visual_servo_config.json`
- `outputs/arm_wrist_tcp_pixel_calibration.json`

如果 YOLO 当前不可用，可以先把配置中的 `detector.mode` 改为 `hsv`，并按现场物块颜色重新设置 HSV 范围。

## 第二阶段：只观察追踪

```bash
python3 tools/run_arm_wrist_block_tracker.py
```

画面定义：

- 绿色十字：夹爪 TCP 的标定目标像素；
- 黄色斜十字：多帧滤波后的物块中心；
- 连线：当前像素误差；
- `ALIGNED`：误差进入死区并通过稳定性检查。

该工具只读相机、显示和记录，不发布 ROS 关节命令，不打开串口。日志位于 `outputs/arm_wrist_block_tracker/tracking.jsonl`。

## 第三阶段：标定图像雅可比

物块稳定、机械臂保持观察姿态时，分别让 `j1/j2/j3` 做很小的正向扰动，例如 `+0.02 rad`，记录每次扰动前后物块中心像素变化：

```text
J = [du/dj1  du/dj2  du/dj3
     dv/dj1  dv/dj2  dv/dj3]
```

把测量结果写入配置的 `image_jacobian.pixels_per_radian` 并将 `calibrated` 改为 `true` 后，追踪工具才会显示受限的关节微调建议。`j4` 保持锁定。

真实闭环执行必须另外满足：底盘停止、单目标连续稳定、目标不贴图像边界、丢失目标立即停止、每周期关节变化不超过 `0.02 rad`，并经过 MoveIt 碰撞检查。当前版本不执行真实动作。

## 三维标定升级

需要跨距离、跨高度抓取时，应增加：

1. 棋盘格相机内参标定；
2. AprilTag 标定板与 12-20 个不同机械臂姿态的 eye-in-hand 手眼标定；
3. `Link4 -> camera` 和 `Link4 -> gripper_tcp` 两个刚体变换；
4. 单目射线与地面平面求交，或增加末端深度相机。

D435 继续负责底盘接近和粗略深度，腕部 USB 相机负责停稳后的近场二维精对准。
