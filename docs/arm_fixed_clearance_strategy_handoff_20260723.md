# 固定停车位机械臂除障策略交接简报 - 2026-07-23

## 给 GPT 的任务

请以 ROS 2 Humble、MoveIt 2、低成本总线舵机机械臂和机器人功能安全工程师的视角，
基于本简报及随附仓库文件，制定“固定停车位、固定物块”的机械臂除障下一步实施策略。

当前只讨论从文件、配置和仿真开始的安全推进路径。不要把仿真可达、空载轨迹可行或
夹爪事件模拟解释为真实抓取、接触或除障能力已经成立。

请优先回答：

1. `configs/arm_fixed_clearance_points.json` 应采用什么最终字段、单位、坐标系和校验规则。
2. `tools/run_arm_fixed_clearance_no_load_plan.py` 应复用哪些现有模块，如何组织 waypoint、
   MoveIt 请求、夹爪事件、PlanningScene、轨迹输出和失败处理。
3. `src/primitives/safety_gate.py` 应如何新增显式阶段参数，使
   `phase=no_load_dryrun` 只允许无硬件、无接触的 `ARM_CONTROLLED_CLEAR` 计划验证，
   同时继续默认阻断硬件执行、接触和真实除障。
4. D0/D1/D2/D3 各阶段需要哪些输入、门条件、证据、成功标准和声明边界。
5. 进入实机标定前，还缺哪些碰撞模型、坐标变换、关节/舵机映射和测试。
6. 给出按风险和依赖排序的文件级实施计划、测试矩阵及回退条件。

## 目标任务边界

首版任务是固定工位 pick-place，不是行驶中的动态清障：

```text
车辆到达固定停车位
-> 底盘锁定，cmd_vel 保持 0
-> 机械臂从固定相对位置抓取固定物块
-> 把物块移动到固定侧边放置区
-> 机械臂回到安全姿态
-> 保存轨迹、门状态和结果证据
```

第一版允许使用人工标定的固定点。视觉只负责复核和留证，不作为首版机械臂闭环控制输入。

## 已确认事实

### 模型与规划

- 机械臂按 `j1`、`j2`、`j3`、`j4` 四个运动自由度建模。
- MoveIt group 名称为 `arm`。
- 规划链为 `base_link -> link4_tip_link`。
- `link4_tip_link` 是当前末端 TCP；不能用 `Link4` 几何中心替代。
- 第 5 个舵机当前按夹爪 open/close 离散事件处理，不进入 MoveIt group。
- 当前夹爪没有完整 URDF、接触力模型或抓取稳定性验证。

### 仿真验证

`link4_tip_link` 已完成 1000 个保守地面任务目标的 RViz/fake-state 到达测试：

```text
requested_count: 1000
completed_count: 1000
planned_count: 1000
reached_count: 1000
failed_plan_count: 0
failed_reach_count: 0
max_tcp_error_m: 0.007177084987072778
mean_tcp_error_m: 0.0025150740320270797
```

该结果只证明当前模型和测试条件下的仿真规划/回放可达性，不证明：

- 实机 TCP 精度；
- 舵机 pulse 与 URDF 关节角一致；
- 真实车体、D435、N10P 和地面碰撞安全；
- 夹爪能抓住物块；
- 机械臂可以接触或移除障碍物。

### 当前阶段

Arm-D 分阶段定义：

```text
Arm-D0: clearance candidate dry-run
Arm-D1: no-load clearance trajectory plan
Arm-D2: soft-object contact test
Arm-D3: controlled obstacle displacement
```

当前实现只覆盖 D0 候选 dry-run 和 D1 的规划语义。D2/D3 尚未验证。

### 当前安全门

`src/primitives/safety_gate.py` 当前在 `execution_mode == "hardware_gated"` 时，
无条件阻断 `ARM_CONTROLLED_CLEAR`：

```text
ARM_CONTROLLED_CLEAR_not_enabled_in_current_stage
```

这个默认阻断必须保留。拟讨论的 `phase=no_load_dryrun` 只能形成更窄的仿真/计划通道，
不能成为硬件放行开关。

## 已建议但尚未实现的文件

```text
configs/arm_fixed_clearance_points.json
tools/run_arm_fixed_clearance_no_load_plan.py
tools/run_arm_fixed_clearance_hardware_once.py
docs/arm_fixed_obstacle_clearance_validation_YYYYMMDD.md
```

本轮优先考虑前两个文件以及安全门的窄通道修改。硬件执行脚本不应在 D1 证据完成前实现。

固定点配置初始草案：

```json
{
  "frame": "base_link",
  "description": "固定停车位机械臂除障点位 - 待实机标定",
  "pick": {
    "pre_grasp_tcp_xyz_m": [0.0, 0.0, 0.0],
    "grasp_tcp_xyz_m": [0.0, 0.0, 0.0],
    "gripper_close_at": "grasp"
  },
  "place": {
    "pre_place_tcp_xyz_m": [0.0, 0.0, 0.0],
    "place_tcp_xyz_m": [0.0, 0.0, 0.0],
    "gripper_open_at": "place"
  },
  "home": {
    "joint_angles_deg": [0, 0, 0, 0],
    "label": "safe_idle_home_like_6b"
  },
  "keep_out_zones": ["vehicle_body", "D435_camera", "N10P_lidar"]
}
```

草案中的全零点位是未标定占位符，任何代码都不得把它们解释为可执行硬件目标。

## 不可突破的约束

- 默认状态继续禁止硬件写入。
- `phase` 缺失、未知或拼写错误时必须 fail closed。
- `no_load_dryrun` 必须满足：
  - `hardware_executed=false`
  - `serial_port_opened=false`
  - `serial_bytes_written=0`
  - `contact_allowed=false`
  - `obstacle_removal_allowed=false`
  - `published_cmd_vel=false`
- 机械臂阶段要求底盘静止并有 `base_zero` 证据。
- 不允许直接发布 `cmd_vel` 或绕过底盘安全守护。
- 不允许直接发送未经 `src/arm_safety.py` 校验的舵机 pulse。
- 仿真关节限制不能直接作为硬件关节限制。
- 固定点未标定时，只允许做结构校验、占位检测和明确标记的不可执行 dry-run。
- D2 只允许泡沫或轻质软物块，并要求人工监督、急停和温升/堵转观察。
- 只有 D3 证据成功后，才能在限定场景下记录 `obstacle_removed=true`。

## 建议动作序列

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

MoveIt 只规划机械臂 waypoint。夹爪 open/close 应作为带时间和 waypoint 绑定信息的事件，
而不是伪装成 MoveIt `arm` group 的关节。

## 当前主要缺口

1. 固定停车位、抓取区和放置区的坐标系约定尚未冻结。
2. pick/place TCP 坐标尚未实机标定。
3. `safe_idle_home_like_6b` 的舵机 pulse、URDF 关节角和 SRDF home 尚未形成统一映射。
4. 车体、D435、N10P、地面和物块的 PlanningScene 几何尚未冻结。
5. `link4_tip_link` 到真实夹爪接触中心的工具偏移可能仍需标定。
6. 缺少固定点 JSON schema 和不可执行占位值检测。
7. 缺少固定点 no-load MoveIt 规划脚本及标准输出格式。
8. 安全门没有独立 `phase` 字段及对应测试。
9. 缺少连续 waypoint 的速度、加速度、最小间隙和回退策略定义。
10. 缺少 D1 重复运行证据模板和 D2/D3 独立硬件门设计。

## 需要 GPT 输出的格式

请按以下结构输出，不要只给原则性建议：

1. **关键判断**：当前最合理的技术路线及不采用其他路线的原因。
2. **状态机**：D0-D3 的状态、输入、门条件、输出、禁止事项和升级条件。
3. **配置契约**：给出建议的完整固定点 JSON 示例及字段校验规则。
4. **规划脚本设计**：模块划分、数据流、MoveIt 接口、PlanningScene、夹爪事件和输出文件。
5. **安全门设计**：建议的函数签名、阶段枚举、fail-closed 逻辑和兼容性处理。
6. **文件级改动清单**：逐文件说明新增/修改内容和依赖顺序。
7. **测试矩阵**：至少覆盖静态检查、单元测试、无 ROS dry-run、MoveIt 仿真和未来实机门禁。
8. **证据与声明边界**：每阶段允许记录或宣传什么，不允许记录或宣传什么。
9. **风险清单**：按严重度排序，并给出触发条件、检测方法和回退动作。
10. **实施顺序**：拆成今天可完成、需要 Ubuntu/ROS、需要机械臂硬件三个批次。

所有建议必须明确区分：

- 纯配置/结构验证；
- MoveIt 计划生成；
- RViz/fake-state 回放；
- 实机空载动作；
- 软物块接触；
- 真实受控位移。

## 随附材料优先级

### 第一优先级：直接决策依据

```text
docs/mechanical_arm_fixed_obstacle_clearance_reference_20260723.md
docs/windows_mechanical_arm_collaboration_review_20260723.md
docs/arm_d_clearance_staging_20260701.md
src/primitives/safety_gate.py
tools/generate_moveit_gripper_sim_pick_place_plan.py
tools/test_moveit_arm_multi_reach.py
configs/arm_safety_config.json
configs/primitive_registry.yaml
```

### 第二优先级：验证和安全背景

```text
docs/mechanical_arm_moveit_tcp_reach_20260712.md
docs/mechanical_arm_1_import_audit_20260711.md
docs/arm_b_no_load_dry_run_safety_plan_20260629.md
docs/arm_c1_hardware_gate_script_design_20260630.md
src/arm_safety.py
schemas/safety_gate.schema.json
```

### 第三优先级：模型和 MoveIt 契约

```text
sim/mechanical_arm_1_description/urdf/mechanical_arm_1_visual.urdf
sim/mechanical_arm_1_moveit_config/srdf/mechanical_arm_1.srdf
sim/mechanical_arm_1_moveit_config/config/joint_limits.yaml
sim/mechanical_arm_1_moveit_config/config/kinematics.yaml
sim/mechanical_arm_1_moveit_config/config/ompl_planning.yaml
```

## 推荐起始立场

在没有新证据推翻之前，建议采用以下起始立场：

1. 先冻结配置契约和阶段状态机。
2. 先实现不会访问硬件的固定点 no-load 规划。
3. 使用独立 `phase` 枚举形成窄通道，并保持 `execution_mode` 与硬件门正交。
4. 对未标定占位值、缺失 keep-out、未知 frame 和不完整 home 映射一律 fail closed。
5. 完成 D1 仿真证据和审查后，再单独设计 D2 硬件接触门。

