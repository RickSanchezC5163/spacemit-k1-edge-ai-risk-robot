# Win 端机械臂协作核查清单 - 2026-07-23

## 目的

本文只针对机械臂部分，用于 Win 端同学核查当前仓库里已经完成的机械臂模型、MoveIt 配置、末端 TCP 测试、夹爪模拟逻辑和后续实机空间校准方案。

当前本机仓库：

```text
/Users/Zhuanz/Documents/GitHub/edge-ai-robot-k1
```

当前重点结论：

- 机械臂按 **4 个运动自由度** 建模：`j1`、`j2`、`j3`、`j4`。
- 当前 MoveIt group 为 `arm`，规划链为 `base_link -> link4_tip_link`。
- `link4_tip_link` 是第四截末端 TCP，用于评估真实末端到达误差。
- 第 5 个舵机如果是夹爪开合，则不参与空间位姿标定，只单独标定开/合；如果第 5 个舵机是某个关节的联动舵机，则需要额外标定同步偏置。
- 当前 USB 摄像头没有写入稳定版 URDF；之前手动调位姿效果不稳定，已先回退到无摄像头的机械臂稳定模型。

## Git 状态说明

机械臂主要内容已经在历史提交中：

```text
32f43eb Add MoveIt TCP reach validation
d13afcc Show mechanical arm collision geometry in RViz
5666859 Disable mechanical arm collision geometry
bd6d968 Align mechanical arm base axis to Z up
57d01b3 Add debug visuals for mechanical arm
f8a7ab5 Add mechanical arm RViz axes display
27c3d24 Sync mechanical arm SW2URDF import
```

当前工作区另有 Win 协作/底盘运动相关未提交内容，不属于本机械臂核查范围。Win 端核查机械臂时，优先看本文列出的文件。

## 机械臂关键文件

### 模型与显示

```text
assets/sw2urdf_raw/mechanical_arm_1/
sim/mechanical_arm_1_description/
sim/mechanical_arm_1_description/urdf/mechanical_arm_1_visual.urdf
sim/mechanical_arm_1_description/meshes/base_link.STL
sim/mechanical_arm_1_description/meshes/Link1.STL
sim/mechanical_arm_1_description/meshes/Link2.STL
sim/mechanical_arm_1_description/meshes/Link3.STL
sim/mechanical_arm_1_description/meshes/Link4.STL
sim/mechanical_arm_1_description/config/arm_display.rviz
sim/mechanical_arm_1_description/launch/display.launch.py
```

核查重点：

- STL 比例是否正确。
- `base_axis_fix` 后，机械臂底座正方向是否为 `Z+` 向上。
- `j1` 到 `j4` 的旋转方向是否和真实舵机动作一致。
- 当前模型只保留 Link4 末端 TCP，没有稳定的 USB 摄像头模型。

### MoveIt 配置

```text
sim/mechanical_arm_1_moveit_config/
sim/mechanical_arm_1_moveit_config/srdf/mechanical_arm_1.srdf
sim/mechanical_arm_1_moveit_config/config/joint_limits.yaml
sim/mechanical_arm_1_moveit_config/config/kinematics.yaml
sim/mechanical_arm_1_moveit_config/config/ompl_planning.yaml
sim/mechanical_arm_1_moveit_config/config/moveit.rviz
sim/mechanical_arm_1_moveit_config/launch/demo.launch.py
```

当前 MoveIt group：

```xml
<group name="arm">
  <chain base_link="base_link" tip_link="link4_tip_link"/>
</group>
```

当前 home：

```text
j1 = 0.0
j2 = 0.0
j3 = 0.0
j4 = 0.0
```

注意：RViz 手动调出来更像实物 home 的测试姿态在测试脚本里记录为：

```text
j1 = 0.415948
j2 = -1.5708
j3 = 1.8
j4 = -0.636802
```

Win 端核查建议：如果真实机械臂上电 home 更接近上述姿态，应讨论是否把 SRDF 的 `home` 从全 0 改为该姿态，或者单独新增 `field_home`。

## 当前 URDF 关键参数

URDF 文件：

```text
sim/mechanical_arm_1_description/urdf/mechanical_arm_1_visual.urdf
```

### 坐标与 TCP

底座修正：

```xml
<joint name="base_axis_fix" type="fixed">
  <origin xyz="0 0 0" rpy="0 -1.5708 0" />
  <parent link="base_link" />
  <child link="arm_base_link" />
</joint>
```

第四截末端 TCP：

```xml
<link name="link4_tip_link" />
<joint name="link4_tip_joint" type="fixed">
  <origin xyz="-0.100 0.118 0.105" rpy="0 0 0" />
  <parent link="Link4" />
  <child link="link4_tip_link" />
</joint>
```

核查重点：

- `link4_tip_joint` 的 `xyz="-0.100 0.118 0.105"` 是否真在第四截最末端。
- 如果机械同学有 CAD 端末端坐标，应直接对比这个 offset。
- 这个 TCP 现在是 MoveIt 到达测试的评估点，后续抓取/排障也应继续用它，而不是 Link4 几何中心。

### 关节轴与范围

当前 URDF 关节范围：

```text
j1: lower -1.5708, upper  1.5708, axis  0       0       -1
j2: lower -1.5708, upper  1.2217, axis -0.90648 -0.42225 0
j3: lower -1.2217, upper  2.6180, axis -0.90648 -0.42225 0
j4: lower -1.5708, upper  1.5708, axis  0.90648  0.42225 0
```

核查重点：

- `j2`、`j3`、`j4` 的正方向是否符合真实动作。
- `j3` 上界已放宽到 `2.6180 rad`，对应约 150 度。
- `j2` 下界为 `-1.5708 rad`，对应约 -90 度。
- 这些是仿真/规划限制，不应直接当作舵机硬件极限。

## MoveIt TCP 到达验证

测试文档：

```text
docs/mechanical_arm_moveit_tcp_reach_20260712.md
```

测试脚本：

```text
tools/visual_moveit_arm_reach_stress.py
```

最终 1000 次 RViz/fake-state 到达测试结果：

```text
requested_count: 1000
completed_count: 1000
planned_count: 1000
reached_count: 1000
failed_plan_count: 0
failed_reach_count: 0
max_tcp_error_m: 0.007177084987072778
mean_tcp_error_m: 0.0025150740320270797
skipped_by_height: 6
```

说明：

- 该测试不是实机执行，是 RViz/fake-state visual execution。
- 测试评估点是 `link4_tip_link`。
- Marker topic 为 `/visual_reach_stress_markers_world`。
- 颜色含义：
  - green：起始 TCP
  - blue：目标 TCP
  - red：轨迹执行后的实际 TCP
  - yellow：起点到终点连线

本地证据路径：

```text
outputs/moveit_arm_visual_ground_tcp_direct_marker_1000/run.log
outputs/moveit_arm_visual_ground_tcp_direct_marker_1000/visual_reach_stress.json
outputs/moveit_arm_visual_ground_tcp_direct_marker_1000/visual_reach_stress.md
```

注意：`outputs/` 当前作为本地证据目录，不一定提交到 Git。

## 夹爪模拟逻辑

当前还没有完整机械夹爪 URDF，因此夹爪按离散事件模拟，不进入 MoveIt joint group。

相关脚本：

```text
tools/generate_moveit_gripper_sim_pick_place_plan.py
tools/test_moveit_arm_multi_reach.py
```

当前模拟动作序列：

```text
home_closed_start
open_before_motion
pre_grasp_above_ground
lower_to_ground_pick
close_on_ground
lift_with_closed_gripper
transfer_to_place_side
lower_to_place
release_at_place
retreat_open
home_closed_end
```

核查重点：

- MoveIt 只规划 `j1`-`j4`。
- 夹爪 `open/close` 只是附着在 waypoint 上的事件。
- 该序列适合演示“排障动作候选”，不代表真实夹爪接触力、碰撞或抓取已经验证。

## 4DOF + 5 舵机空间校准建议

### 先确认第 5 个舵机类型

情况 A：第 5 个舵机是夹爪开合。

```text
空间位姿校准：只校 j1-j4
夹爪校准：单独校 open / half / close
```

情况 B：第 5 个舵机是某个关节的双舵机联动。

```text
空间位姿校准：仍然是 4DOF
额外工作：校第 5 舵机与主舵机的同步偏置、方向和限位
```

### 最低动作数

如果只做舵机零点和方向初校：

```text
home
j1 正向
j2 正向
j3 正向
j4 正向
第 5 舵机单独动作
```

最低约 **6 个动作**。

这个只能确认“方向和零点大致对”，不足以确认空间位置精度。

### 推荐动作数

用于排障任务的空间校准，建议至少：

```text
基础关节标定：9 个姿态
地面任务点验证：10-20 个姿态
夹爪开合标定：3 个动作
```

合计约 **22-32 个动作**。

### 推荐标定姿态

基础 9 姿态：

```text
1. home / field_home
2. j1 left
3. j1 right
4. j2 upper
5. j2 lower
6. j3 retract
7. j3 extend
8. j4 pitch_down
9. j4 pitch_up
```

地面任务验证点：

```text
10-15 个地面目标点，覆盖左前、中前、右前、近距离、中距离、低位抓取位。
```

夹爪 3 姿态：

```text
open
half
close
```

每个姿态建议记录：

```text
servo_id / pulse
joint_name
expected_angle_rad
actual_marker_position_xyz
tcp_measured_xyz
camera_frame 可见性
是否自碰撞/穿模
备注
```

## Win 端无需 ROS 的核查命令

XML 格式核查：

```bash
python - <<'PY'
import xml.etree.ElementTree as ET
for path in [
    "sim/mechanical_arm_1_description/urdf/mechanical_arm_1_visual.urdf",
    "sim/mechanical_arm_1_moveit_config/srdf/mechanical_arm_1.srdf",
]:
    ET.parse(path)
    print("OK", path)
PY
```

YAML/文本人工核查：

```text
sim/mechanical_arm_1_moveit_config/config/joint_limits.yaml
sim/mechanical_arm_1_moveit_config/config/kinematics.yaml
sim/mechanical_arm_1_moveit_config/config/ompl_planning.yaml
```

Python 静态编译核查：

```bash
python -m py_compile \
  tools/visual_moveit_arm_reach_stress.py \
  tools/test_moveit_arm_multi_reach.py \
  tools/generate_moveit_gripper_sim_pick_place_plan.py
```

输出 JSON 核查：

```bash
python -m json.tool outputs/moveit_arm_visual_ground_tcp_direct_marker_1000/visual_reach_stress.json
```

如果 Win 端没有 `outputs/`，则只核查已提交的代码和文档；1000 次结果由 `docs/mechanical_arm_moveit_tcp_reach_20260712.md` 作为摘要依据。

## Ubuntu / ROS2 端复测入口

机械臂 RViz 显示：

```bash
cd /home/ubuntu/Documents/GitHub/edge-ai-robot-k1
source /opt/ros/humble/setup.bash
colcon build --base-paths sim --symlink-install
source install/setup.bash

ros2 launch mechanical_arm_1_description display.launch.py
```

MoveIt demo：

```bash
ros2 launch mechanical_arm_1_moveit_config demo.launch.py
```

1000 次 TCP 到达测试：

```bash
python3 tools/visual_moveit_arm_reach_stress.py \
  --count 1000 \
  --profile ground \
  --output-dir outputs/moveit_arm_visual_ground_tcp_direct_marker_1000 \
  --allowed-planning-time-s 0.8 \
  --call-timeout-s 3.0 \
  --joint-tolerance-rad 0.001 \
  --reach-tolerance-m 0.04 \
  --tcp-z-min -0.05 \
  --tcp-z-max 0.22 \
  --publish-hz 60 \
  --playback-scale 0.10 \
  --min-point-dt-s 0.003 \
  --dwell-s 0.01 \
  --settle-s 0 \
  --final-hold-s 0.08 \
  --checkpoint-every 25
```

## 文件哈希

以下 SHA256 用于 Win 端确认关键文件版本：

```text
8631df2873010cf6235c149e28f3ad038a14615d25aa348a051ffbc0ec652036  docs/mechanical_arm_1_import_audit_20260711.md
ca523757af64a5aa13206b8d620db7583e925f051f8f8c13d4b53c33f11d0ea2  docs/mechanical_arm_moveit_tcp_reach_20260712.md
0338ff6df5519cb04ef4d5676a1b5b55c866d89167e86f83048a1f14493a88b0  sim/mechanical_arm_1_description/urdf/mechanical_arm_1_visual.urdf
a571b2d90355975ea90a9f20c376e1700a564c3e72d29ba427e0cb5bbd4c2a26  sim/mechanical_arm_1_description/config/joint_names.yaml
e494db64e557ec2e909fafeaa44524f0c0e165e848a332a47df2f9f4084d08f5  sim/mechanical_arm_1_description/config/arm_display.rviz
f22f7d6563000fc4a607af7de8b97d0a60980df9fb2d2a792554b08abae380c8  sim/mechanical_arm_1_description/launch/display.launch.py
f7a7434baf88b414899e8a88e7f4cd6f40657fe6e093ffe43a3e3441e82d8935  sim/mechanical_arm_1_moveit_config/srdf/mechanical_arm_1.srdf
3fceb9e5230c8e0d1d71a437049fc9409b7b4da30259844a7ddc9cba8f1a4669  sim/mechanical_arm_1_moveit_config/config/joint_limits.yaml
75b16ea3cdc10cd68f133ca3f5446a6667a87618c0659a8421d41baec1349dd6  sim/mechanical_arm_1_moveit_config/config/kinematics.yaml
8f6b7caa6c472d959394c4a3cc4e7302285dbd5b9591729cd333fb3326921592  sim/mechanical_arm_1_moveit_config/config/ompl_planning.yaml
e23cd9a7f21a97ebb616f9ed21eee63d2be2d44a52e9b42bc2b0e7d68afcf086  sim/mechanical_arm_1_moveit_config/config/moveit.rviz
9ccec33c47e026f09fdef21720d1510f912d7ea8e478bd736760ab2b19f526b7  sim/mechanical_arm_1_moveit_config/launch/demo.launch.py
9cd4ce531656c5431ca383cdfaea0153408b888835bf50887efb43a627369b7a  tools/visual_moveit_arm_reach_stress.py
870755948174885f1b338d9879e432e21a168d03911d18b5ca7b876db1ccc840  tools/test_moveit_arm_multi_reach.py
c570389d1ec32aefee666d6198de90620f0c8493762a72dc451800ddc7b8ca34  tools/generate_moveit_gripper_sim_pick_place_plan.py
8e834d5402130ce15e33185427cb42a0a598b334b9a88ab3a9022a38dcc869db  outputs/moveit_arm_visual_ground_tcp_direct_marker_1000/visual_reach_stress.md
d8df28424f8f1e1d043398ec1fbe94df2ecc0ae9a78bf65d68c644ff76e95320  outputs/moveit_arm_visual_ground_tcp_direct_marker_1000/visual_reach_stress.json
```

## Win 端反馈模板

```text
核查人：
核查日期：

1. 机械结构/URDF 坐标：
   通过 / 需修改：
   问题：

2. j1-j4 关节方向与限位：
   通过 / 需修改：
   问题：

3. link4_tip_link TCP 位置：
   通过 / 需修改：
   问题：

4. 4DOF + 5 舵机解释：
   第 5 舵机类型：夹爪 / 联动关节 / 其他
   是否需要进入 MoveIt：是 / 否
   问题：

5. MoveIt 配置：
   通过 / 需修改：
   问题：

6. 夹爪模拟动作：
   通过 / 需修改：
   问题：

7. 建议下一步：
   修改 URDF / 修改 SRDF home / 实机标定 / 等机械新文件 / 其他
```
