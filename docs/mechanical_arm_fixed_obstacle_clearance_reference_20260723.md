# 固定停车位机械臂除障思路与参考文件 - 2026-07-23

## 任务边界

本任务不是行驶中动态清障，而是固定工位 pick-place：

```text
车辆到达固定停车位
-> 底盘锁定，cmd_vel 保持 0
-> 机械臂抓取固定相对位置的物块
-> 将物块移动到侧边放置区
-> 机械臂回安全姿态
-> 记录 obstacle_removed / evidence
```

因此第一版不需要完整自主视觉闭环。推荐把停车位、物块、放置区都定义在
`base_link` 或机械臂底座坐标系下，先用实测坐标表和 MoveIt 固定轨迹完成
验证；视觉只作为复核证据，不作为首版闭环输入。

## 当前可复用结论

- 当前机械臂模型按 `j1`-`j4` 作为 4 个运动自由度建模，MoveIt group 为 `arm`。
- 末端评估点继续使用 `link4_tip_link`，不要用 `Link4` 几何中心替代 TCP。
- 第 5 舵机按夹爪 open/close 离散事件处理，不进入 MoveIt group。
- 已有 1000 次 `link4_tip_link` 地面任务 TCP 到达验证，结果适合支撑固定点除障的 no-load 规划入口。
- 真实物块清障必须晚于 no-load、软物块接触、受控位移三阶段验证，不能直接从 dry-run 跳到实物清障声明。

## 推荐技术路线

1. **固定点标定**
   - 记录停车位下物块中心、预抓取点、抓取点、放置点、回撤点。
   - 坐标统一写成 `base_link` 或 `arm_base_link` 下的 TCP 目标。
   - 每个点记录 `tcp_xyz`、夹爪状态、预期舵机 pulse 或 MoveIt joint 角度。

2. **MoveIt no-load 轨迹**
   - 使用 `link4_tip_link` 规划：
     `home -> pre_grasp -> grasp -> lift -> transfer -> place -> retreat -> home`。
   - 夹爪只挂事件：
     `open_before_motion`、`close_on_ground`、`release_at_place`。
   - 在 PlanningScene 中加入地面、车体/D435/N10P keep-out 和物块近似碰撞体。

3. **实机空载验证**
   - 底盘固定，`base_zero_ok=true`。
   - 不接触物块，跑完整轨迹 3-10 次。
   - 记录是否碰车体、是否越限、是否能稳定回 `safe_idle_home_like_6b`。

4. **软物块接触验证**
   - 只允许泡沫/轻质方块。
   - 接触力、堵转、温升、急停流程必须由人工监督。
   - 该阶段可声明 `contact_allowed=true`，但仍不声明真实除障成功。

5. **受控除障验证**
   - 物块材质、尺寸、重量固定。
   - 成功标准：夹取后物块离开通行区并落在侧边放置区，机械臂回安全位。
   - 证据中才允许 `obstacle_removed=true`，并限定为“固定停车位、固定物块”的受控清障。

## 动作序列建议

```text
0. base_lock_confirm
1. home_closed_start
2. open_before_motion
3. move_pre_grasp_above_block
4. lower_to_grasp
5. close_gripper_on_block
6. lift_with_closed_gripper
7. transfer_to_side_place
8. lower_to_place
9. release_at_place
10. retreat_open
11. home_closed_end
12. evidence_record
```

建议固定点表后续独立成 JSON，例如：

```json
{
  "frame": "base_link",
  "pick": {
    "pre_grasp_tcp_xyz_m": [0.0, 0.0, 0.0],
    "grasp_tcp_xyz_m": [0.0, 0.0, 0.0]
  },
  "place": {
    "pre_place_tcp_xyz_m": [0.0, 0.0, 0.0],
    "place_tcp_xyz_m": [0.0, 0.0, 0.0]
  }
}
```

上面的数值必须由实机标定填入，不建议从仿真占位参数直接抄到硬件。

## 必要安全门

执行真实硬件前至少满足：

- `base_zero_ok_before=true`
- `published_cmd_vel_during_arm=false`
- `hardware_access_allowed=true`
- `serial_write_allowed=true`
- `contact_allowed` 与当前阶段一致
- `obstacle_removal_allowed` 只在受控除障阶段为 true
- 每步 pulse、joint limit、step delta、耦合约束通过
- N10P、D435、车体 keep-out 不被侵入
- 心跳、急停、人工监督在线

当前 `src/primitives/safety_gate.py` 对 `ARM_CONTROLLED_CLEAR` 仍是默认阻断，
这是正确的保守状态。只有完成 D1/D2 证据后，才应新增一个显式硬件门或
受控测试参数来放开。

## 本地参考文件

### 新增协作核查输入

```text
当前 Windows 可读副本:
C:/Users/13578/OneDrive/xwechat_files/wxid_2rbkv01sac4h22_f1f3/msg/file/2026-07/windows_mechanical_arm_collaboration_review_20260723.md

仓库目标路径，本工作区当前未检测到，需从 Mac/协作侧同步:
docs/windows_mechanical_arm_collaboration_review_20260723.md
```

### 机械臂模型与 MoveIt

```text
docs/mechanical_arm_1_import_audit_20260711.md
docs/mechanical_arm_moveit_tcp_reach_20260712.md
sim/mechanical_arm_1_description/urdf/mechanical_arm_1_visual.urdf
sim/mechanical_arm_1_description/config/joint_names.yaml
sim/mechanical_arm_1_description/config/arm_display.rviz
sim/mechanical_arm_1_description/launch/display.launch.py
sim/mechanical_arm_1_moveit_config/srdf/mechanical_arm_1.srdf
sim/mechanical_arm_1_moveit_config/config/joint_limits.yaml
sim/mechanical_arm_1_moveit_config/config/kinematics.yaml
sim/mechanical_arm_1_moveit_config/config/ompl_planning.yaml
sim/mechanical_arm_1_moveit_config/config/moveit.rviz
sim/mechanical_arm_1_moveit_config/launch/demo.launch.py
assets/sw2urdf_raw/mechanical_arm_1/
```

### 除障/夹取规划与验证

```text
docs/arm_d_clearance_staging_20260701.md
docs/arm_b_no_load_dry_run_safety_plan_20260629.md
docs/arm_ros_bus_servo_protocol_20260630.md
docs/arm_b0_serial_dryrun_gate_validation_20260630.md
docs/arm_b1_send_home_once_validation_20260630.md
docs/arm_b2_b3_no_load_validation_20260630.md
docs/arm_c0_map_to_arm_dryrun_20260630.md
docs/arm_c1_map_gated_no_load_validation_20260630.md
docs/arm_c1_live_base_zero_precheck_20260630.md
docs/competition_final_component_design_20260701.md
```

### 配置、原语与执行脚本

```text
configs/arm_safety_config.json
configs/primitive_registry.yaml
configs/action_semantics.yaml
configs/arm_b_no_load_sample_v0_candidate.json
src/arm_safety.py
src/primitives/arm_primitives.py
src/primitives/safety_gate.py
tools/generate_moveit_gripper_sim_pick_place_plan.py
tools/test_moveit_arm_multi_reach.py
tools/visual_moveit_arm_reach_stress.py
tools/run_arm_d_clearance_dryrun.py
tools/generate_arm_b_no_load_dry_run_plan.py
tools/run_arm_b3_no_load_sample_sequence.py
tools/run_arm_c1_map_gated_no_load_once.py
tools/run_arm_b1_send_home_once.py
tools/run_arm_b2_single_servo_no_load.py
tools/run_arm_b2_id1_with_id2_support_no_load.py
```

### 本地输出证据

```text
outputs/moveit_gripper_sim_pick_place_plan_v1/
outputs/moveit_arm_multi_reach_test_v1/
outputs/moveit_arm_visual_ground_tcp_direct_marker_1000/
outputs/arm_d_clearance_v1/d0_dryrun/
```

`outputs/` 可能被 `.gitignore` 忽略；若需要交付，应把摘要写入 `docs/`，把原始
JSON/日志作为本地证据包保存。

## 官网与上游参考

### Yahboom DOFBOT SE

```text
https://www.yahboom.com/study/DOFBOT_SE
https://www.yahboom.net/study/DOFBOT_SE
https://github.com/YahboomTechnology/DOFBOT-SE
```

中文官网资料提取码按协作消息记录为：`oyup`。

重点查阅课程：

```text
快速上手：标定偏移量、机械臂夹持异常解决方案
组装和装配教程：校准机械臂
基础控制教程：控制单个舵机、读取舵机当前位置、一次控制 6 个舵机、机械臂夹方块、大自然搬运工
机械臂 ROS 控制与逆解算：机械臂 ROS 控制、逆解算
三维空间分拣夹取：机器码 ID 分拣、色块颜色/形状分拣、YOLOv11 垃圾识别并分拣
MoveIt2 Course：Configuration、Usage、Drive Real Robot、Cartesian Path、Scene Design、Trajectory Planning、Collision Detection
```

### MoveIt 官方文档

```text
https://moveit.picknik.ai/main/doc/examples/move_group_interface/move_group_interface_tutorial.html
https://moveit.picknik.ai/main/doc/tutorials/planning_around_objects/planning_around_objects.html
https://moveit.picknik.ai/main/doc/examples/planning_scene/planning_scene_tutorial.html
https://moveit.picknik.ai/main/doc/tutorials/pick_and_place_with_moveit_task_constructor/pick_and_place_with_moveit_task_constructor.html
```

## 建议新增的后续文件

如果进入实现阶段，建议新增：

```text
configs/arm_fixed_clearance_points.json
tools/run_arm_fixed_clearance_no_load_plan.py
tools/run_arm_fixed_clearance_hardware_once.py
docs/arm_fixed_obstacle_clearance_validation_YYYYMMDD.md
```

其中 `configs/arm_fixed_clearance_points.json` 存放停车位固定后的 pick/place TCP
点位；`run_arm_fixed_clearance_no_load_plan.py` 只做 MoveIt/no-load 计划；
`run_arm_fixed_clearance_hardware_once.py` 必须带硬件确认参数和安全门；
验证文档记录每一阶段是否允许声明除障成功。
