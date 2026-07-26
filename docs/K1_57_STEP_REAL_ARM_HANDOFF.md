# K1 57 步真实机械臂交接

## 目标

第 1-27 步完成风险巡检和 blockage 定位后，底盘保持零速，机械臂执行一次
`张开 -> 规划接近 -> 夹取 -> 抬升 -> J1 转向路边 -> 放置 -> 退回 Home`。
后验验证通过后从第 28 步继续，最终仍由原 57 步流程生成报告。

## 启动链路

```text
57 步 D435 + SpaceMIT EP YOLO
  -> yolo_risk/alarm_state.json（含 camera_point_xyz_m）
  -> publish_k1_arm_target_from_risk_state.py
  -> /detected_block/point
  -> headless MoveIt 单次规划
  -> run_automatic_arm_yz2_multi_position.py --max-trials 1
  -> 总线舵机夹取、路边放置、回 Home
  -> 两帧目标消失或位置移动 >= 5 cm
  -> arm_clearance/result.json
  -> 第 28 步
```

## 资源分配

| 资源 | 所有者 | 策略 |
| --- | --- | --- |
| D435 | 57 步集成风险进程 | 不启动第二个 RealSense pipeline |
| YOLO | SpaceMIT EP 风险进程 | 保持 `nice=10`、ORT/OpenCV 单线程 |
| 目标点适配 | JSON-to-ROS 节点 | 10 Hz，无推理、无相机、无串口 |
| MoveIt | 交接器 | headless，无 RViz，按需启动 |
| 舵机串口 | 交接器 | 文件锁和单进程独占；预检反馈 2 Hz |
| BLAS/OpenMP | 交接子进程 | 每类线程限制为 1 |
| CPU 亲和性 | 可选 | `K1_ARM_CPUSET=0-3`；默认不强制绑核 |

不建议默认绑核。只有实测发现 MoveIt 被 YOLO 长时间抢占时，才设置
`K1_ARM_CPUSET`，并用 `tools/measure_k1_full_chain_resources.py` 复测。

`prepare` 会先停止旧的 `run_d435_block_rviz_tracker.py` 和 8766 查看器，避免其与
57 步集成 D435 pipeline 争抢设备；任务查看统一使用 8765。ROS 2 传输固定为
`FASTDDS_BUILTIN_TRANSPORTS=UDPv4`，规避 K1 上 CLI daemon/共享内存发现异常。

## 启用

默认模式仍是不会驱动硬件的 `simulated`。修复 CH340/Micro-B 掉线并确认机械臂
位于 Home 后，才显式启用真实交接：

```bash
cd ~/spacemit-k1-edge-ai-risk-robot
export K1_BOOT_MISSION_ARM_MODE=hardware
export K1_ARM_PORT=/dev/serial/by-path/<机械臂控制器稳定路径>
export K1_ARM_HANDOFF_TIMEOUT_S=90
export K1_ARM_RESPONSE_TIMEOUT_S=10
export K1_ARM_NO_RESPONSE_POLICY=continue

bash tools/run_k1_semantic_boot_mission.sh prepare
bash tools/run_k1_semantic_boot_mission.sh start
```

当前设备只能使用 `/dev/ttyUSB1` 时也可以临时覆盖，但比赛部署必须先确认语音 CH340
和机械臂 CH340 不会因枚举顺序交换。

`K1_ARM_RESPONSE_TIMEOUT_S=10` 只限制交接进程首次响应。交接器启动后会立即写
`arm_clearance/progress.json`，随后仍可在 `K1_ARM_HANDOFF_TIMEOUT_S` 内完成动作。
如果 10 秒内没有任何心跳，主任务会先终止整个交接进程组，再写入
`status=skipped_no_response` 并继续第 28 步。该分支不会被报告为机械臂成功。

## 放行条件

`tools/check_k1_arm_handoff_result.py` 同时要求：

```text
status=succeeded
hardware_executed=true
obstacle_removed=true
returned_home=true
automatic_home_attempted=false
base_zero_maintained=true
post_verification.accepted=true
```

其中 `automatic_home_attempted=false` 表示故障后不会盲目自动回 Home；正常规划路径
自身包含回 Home。失败时任务停在第 27 步，禁止自动重试。

## 当前硬件阻断

2026-07-26 K1 上机械臂 CH340 出现 `USB disconnect`、`ch341 urb stopped -32` 和
重新枚举。该问题属于 USB 线缆、供电、接口或控制板连接稳定性，不应通过软件重试
掩盖。完成以下处理前保持 `simulated`：

1. 机械臂与语音模块分配到不同 USB root port，或使用有源 USB hub。
2. 更换短且可靠的 Micro-B 数据线，固定接头，舵机电源独立稳定并共地。
3. 使用 `/dev/serial/by-path` 固定设备身份。
4. 连续读取反馈 5 分钟且 `dmesg` 无断连，再做三次空载全路径。
