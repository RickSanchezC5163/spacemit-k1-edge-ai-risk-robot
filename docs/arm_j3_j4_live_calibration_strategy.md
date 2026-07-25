# J3 / J4 真实反馈校准策略

## 已确认边界

- J1：方向和角度比例已确认。
- J2：方向和角度比例已确认。
- J3：方向已确认，当前 RViz 角度变化幅度偏小，需要重新拟合比例。
- J4：当前 RViz 固定在 home，尚无动态映射，必须重新采点。
- MoveIt 只能读取本轮状态，禁止向实机发送轨迹。

校准顺序固定为 `J4 -> 重新上电回 home -> J3`。不要同时卸力和调整 J3/J4。

## 推荐的 RViz 滑块对照模式

拟合需要已知 URDF 角度。优先用 RViz 滑块把模型调到与实物一致，不依赖当前错误的
J3/J4 映射，也不要求人工读取量角器：

1. MoveIt/RViz 启用 `joint_state_publisher_gui`，由滑块发布 `/joint_states`。
2. 真实反馈桥改发 `/arm_bus/measured_joint_states`，避免与 GUI 抢占话题；原始脉冲
   继续发布 `/arm_bus/raw_feedback`。
3. 手动摆好实物后，仅调整 GUI 中同一个关节，直到 RViz 模型与实物一致。
4. 采点工具同时读取 GUI 角度与真实脉冲：

```bash
python3 tools/calibrate_arm_j3_j4_readback.py capture \
  --joint j4 --label j4_point_1 --angle-from-topic /joint_states
```

推荐直接启动图形采集器：

```bash
python3 tools/arm_j3_j4_calibration_ui.py
```

UI 会显示 ID1-ID5、J3/J4 参考角、最近 20 帧脉冲跨度和采点表。保持姿态静止，
脉冲跨度显示为绿色后再点“采集当前点”。

校准模式下真实反馈桥参数：

```bash
--joint-state-topic /arm_bus/measured_joint_states
```

## 阶段 A：J4 独立标定

1. 底盘断开运动控制，机械臂处于已确认 home，ID1/ID2/ID3 保持力矩。
2. 托住腕部，只卸载 ID4；不要卸载夹爪 ID5。
3. 以 home `-36.486 deg` 为中心，在不碰车体、相机和线束的范围内选择至少四个
   角度点。目标总跨度至少 30 度，推荐相对 home `-20, 0, +20, +35 deg`。
4. 每个角度使用量角器/电子倾角仪确认，再采集 20 帧。单点 ID4 脉冲最大跨度超过
   6 时拒绝该点。
5. 使用 home 强制锚定，拟合：

```text
q4_urdf = intercept + slope * pulse4
```

6. 候选模型在所有采样点最大误差不超过 3 度，回到 home 的误差不超过 1 度。

启动单 ID4 卸力状态桥前必须托住腕部：

```bash
python3 tools/run_arm_bus_servo_state_bridge.py \
  --rate 8 \
  --unload-on-start --unload-ids 4 \
  --confirm-unload I_AM_SUPPORTING_THE_ARM
```

采 home 示例：

```bash
python3 tools/calibrate_arm_j3_j4_readback.py capture \
  --joint j4 --label j4_home --home --angle-from-topic /joint_states
```

## 阶段 B：J3 比例标定

1. 控制板重新上电并回到已确认 home，确认 J4 已重新保持；不要依赖软件自动恢复力矩。
2. 托住第三段，只卸载 ID3，保持 ID2 在 home。若移动时明显顶住、带动 ID2 或出现
   异响，立即停止；改为同时卸载 ID2/ID3，并用量角工具把 J2 固定在 home 角。
3. home 为 `110.008 deg`。考虑当前 home 是避碰姿态，优先向安全抬升侧采点，推荐
   `110, 120, 130, 140 deg`；任何点发生碰撞趋势就缩小范围，但总跨度不得少于 20 度。
4. 每点同时记录 ID2/ID3 的 20 帧中位数。ID2 或 ID3 脉冲跨度超过 6 时拒绝采点。
5. 保留现有 J2/J3 耦合几何换算，使用 home 强制锚定，只重新拟合 J3 输出比例：

```text
q3_urdf = intercept + slope * coupled_geometric_j3
```

   已确认 J3 方向为负，因此候选 `slope` 必须小于 0；当前幅度偏小，预计绝对值会
   大于 1，但以实测拟合为准。
6. 四个采样点最大误差不超过 3 度后，再增加一个未参与拟合的中间验证点。

只卸载 ID3 的启动参数：

```bash
--unload-on-start --unload-ids 3 \
--confirm-unload I_AM_SUPPORTING_THE_ARM
```

## 拟合与接受

采点完成后生成候选文件，不会覆盖正式配置：

```bash
python3 tools/calibrate_arm_j3_j4_readback.py fit --joint both
```

输出：

```text
outputs/arm_j3_j4_candidate_fit.json
```

只有满足以下条件才写入 `configs/arm_joint_calibration_v1.json`：

- 每个关节恰好一个 home 锚点；
- J3 角度跨度至少 20 度，J4 至少 30 度；
- 最大拟合误差不超过 3 度；
- 三次回 home 的脉冲重复性和 RViz 误差均通过；
- 实物与 RViz 在方向、角度和末端姿态上同时一致。
