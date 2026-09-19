# vector_rosbot_manipulation

本包复用现有 `open_manipulator_x`、`open_manipulator_x_moveit` 和 `ros2_control`，不复制厂商驱动。

当前有：

- `joint_trajectory_demo`：标准 `FollowJointTrajectory` 客户端，默认禁用。
- `mock_pick_place_server`：可取消的 dry-run action，用来先联调任务状态机。

真实实现应新增 MoveIt 2 版本的 PickPlace server，保持相同 action：

```text
stow check -> pregrasp -> Cartesian approach -> close
           -> lift -> place -> retreat -> stow
```

每一步都必须检查规划/执行结果、超时和取消。视觉目标要先从相机或 `map`
转换至 MoveIt planning frame。底盘与相机固定杆属于 MoveIt RobotModel；桌面是
外部 planning-scene 物体，不能把二者重复添加成 world collision object。

手动启用轨迹示例前，必须先在仿真中确认 action 名和四个 joint 名：

```bash
ros2 run vector_rosbot_manipulation joint_trajectory_demo \
  --ros-args -p enabled:=true
```

不要在真实机器人附近有人或障碍物时运行示例。

## 抓取物体目录

`config/grasp_objects/catalog.yaml` 覆盖当前 YOLO 使用的 18 类物体。目录只保存
名称、SDF 引用和抓取策略；碰撞尺寸、局部位姿及 mesh URI 在运行时从
`wpr_simulation_ros2/models/<name>/model.sdf` 读取，避免 Gazebo 与 MoveIt 各维护
一份几何数据。

`ObjectCatalog.resolve(name)` 将 SDF box、sphere、cylinder 转成 MoveIt
`SolidPrimitive` 的尺寸顺序，并将 `model://` mesh URI 转成可由
`geometric_shapes` 加载的 `package://wpr_simulation_ros2/...` URI。简单几何体可
直接生成 `moveit_msgs/CollisionObject`：

```python
from vector_rosbot_manipulation.object_catalog import ObjectCatalog

catalog = ObjectCatalog.from_installed_config()
model = catalog.resolve(detected.class_name)
collision_object = model.make_collision_object(model_origin_pose, detected.tracking_id)
```

mesh 物体还需给 `make_collision_object` 传入基于
`geometric_shapes::createMeshFromResource`/Assimp 的 loader。可用以下命令检查某一
名称最终解析出的 MoveIt 参数：

```bash
ros2 run vector_rosbot_manipulation inspect_grasp_object cracker_box
ros2 run vector_rosbot_manipulation inspect_grasp_object cola
```

传入的 pose 必须是目录声明的 `sdf_model_origin`，不是深度图上的可见表面点。
所有抓取 profile 默认 `validated_on_real_hardware: false`；完成 TCP、夹爪开度、
负载和碰撞余量标定前不得用于实机自动执行。

## 最小抓取场景

`config/planning_scene/minimal_dining_table.yaml` 明确关闭整屋 world 几何与
occupancy map，仅保留以下碰撞信息：

- 机器人自身 `body_link` 和 `overhead_camera_mast_link`：直接使用
  `robot_description` 内的 collision，不创建副本。
- 外部环境仅有 `dining_table_surface`：使用有限厚度 box，来源于
  `example.world` 的 `dinning_table_3` 桌面 collision，不包含桌腿和房间其余物体。

桌面只在底盘停稳于 `dining_table_approach` 后加入，并应在恢复导航前移除。其
`map` 位姿为 `(3.7, 4.0, 0.765, yaw=1.57)`：这是由 world 位姿
`(2.7, 2.0, yaw=1.57)` 和当前 map/world 原点 `(-1.0, -2.0, 0)` 换算得到。
未来 pick server 可以直接获取该航点对应的 CollisionObject：

```python
from vector_rosbot_manipulation.planning_scene import MinimalPlanningScene

scene = MinimalPlanningScene.from_installed_config()
scene.validate_robot_description(robot_description)
tables = scene.collision_objects_for_region("dining_table_approach")
```

这里返回的桌面仍在 `map` 坐标系。由于 MoveIt 当前 planning frame 是
`base_link`，server 应在底盘停稳后用 TF 将其转换到 planning frame，再提交给
PlanningScene；不要在导航过程中复用旧的 `map -> base_link` 变换。配置检查命令：

```bash
ros2 run vector_rosbot_manipulation inspect_planning_scene
```

## YOLO 自动目标最小抓取

`pick_object` 每次只处理一个目录物体，命令行只需给出物品名称；默认实际执行，
`--plan-only` 可切换为只规划。节点从 `/vector/perception/detections_3d` 等待
YOLO/RGB-D 三维检测，不再接受手动 XYZ。当前流程为：

```text
检查底盘停止 -> 匹配名称/置信度 -> 收集 3 帧稳定检测
-> 计算当前桌边的目标对齐位姿 -> folded 状态下由 Nav2 短距离二次定位
-> 停稳后丢弃移动期间检测并重新收集 3 帧 -> 转换到 MoveIt planning frame
-> 校验桌面抓取区域 -> 加入桌面
-> 预规划展开、抓取和折叠的全部路径 -> 张开夹爪 -> 展开到抓取准备姿态
-> 按 profile 选择侧抓或顶抓接近 -> 加入目标碰撞体 -> 闭合夹爪
-> 验证双侧接触和稳定失速 -> 将物体附着到末端
-> 保持抓取姿态并分段竖直抬升到最大安全限位
-> 分段返回原抓取姿态 -> 移除附着物 -> 松开夹爪 -> 折叠 -> 移除桌面
```

仿真启动时，MoveIt 会把机械臂置于 `Folded` 状态
`(0°, -84°, 80°, 28°)`，控制器随后保持该位置。原`Home`
姿态被保留，并新增同值的 `Expanded` 抓取准备状态 `(0, -1.0, 0.7, 0.3) rad`。
目标的三帧检测在机械臂仍折叠时完成；只有整条路径预规划成功且
`execute:=true` 时才会展开，抓取完成后自动恢复折叠。真实机器人启动仍沿用原
`Home` 行为。

传感器点是深度图中检测框中心附近的可见表面，不是物体几何中心。在“物体
正对机器人”的约束下，节点使用目录尺寸沿机器人→物体方向向后补偿半个
物体深度；Z 由桌面高度和目录物体高度重建。低矮物体的 TCP 高度会提升到桌面上
`minimum_grasp_height_above_table`，而附着碰撞体仍保持在真实几何中心。

18 类物体均从原始 SDF collision 解析。box/cylinder/sphere 保留原始基本体；
mesh 在运行时读取原始 COLLADA POSITION、单位、scale 和 SDF 局部位姿，生成保守
的 box 用于 MoveIt 附着碰撞。抓取姿态由 `catalog.yaml` 中 profile 的
`preferred_mode` 决定：

- `side`（`cylinder_side`、`upright_box_side`、`bowl_rim`，以及默认侧抓的
  `irregular_mesh`）：保持已验证的 cylinder 水平侧抓，最短水平边作为夹持宽度，
  较长水平边沿接近方向。
- `top`（`flat_box_top`、`low_cylinder_top`、`round_top_or_side`，即 apple）：
  夹爪从**侧上方**沿夹爪轴线接近并闭合，轴线与水平面成 40°~60°。顶抓的抬升/
  返回逻辑与侧抓共用同一套分段竖直抬升代码。

若物体超出桌面有效区、夹爪宽度不足、IK 不可达或 MoveIt 规划失败，仍会安全返回
`无法完成规划`。

**底盘只在抓取规划需要时才移动。** `execute=true` 时的顺序是：

1. **偏轴超阈值 → 先对齐**。节点先算出物体对齐位姿并比较当前朝向的偏轴角；超过
   `base_reposition_align_yaw_threshold`（默认 **20°**）时，先做一次对齐用二次定位，
   再在原地规划。小角度偏轴由 joint1 补偿即可，不值得为它移动底盘；超过 20° 后
   catalogue 的 front-surface 深度假设和桌沿间距都会明显变差。
2. **原地规划**。偏轴未超阈值（或对齐后）在当前位置做完整抓取预规划；成功就直接
   抓取，不再有额外底盘动作（日志会写明"原始位置即可完成抓取规划，直接抓取"）。
3. **原地规划失败 → 底盘二次定位**（任何规划失败都算，包括可达性、MoveIt 碰撞、
   关节限位等，因为这些都与底盘位姿相关）。定位保持最后航点所在的同一桌边，只沿
   桌边对齐物体并朝向物体，不会绕到另一侧破坏"物体正对机器人"的抓取假设；底盘
   中心位于桌面 footprint 外 `base_reposition_table_clearance`（默认 `0.50 m`，
   大于 `robot_radius=0.40 m` 加 `footprint_padding=0.05 m`），且移动量受
   `base_reposition_max_translation`（默认 `0.80 m`）限制。候选位姿先通过解析 IK
   的完整接近/抬升检查；导航时机械臂保持 folded，Nav2 成功且底盘停稳后才按新 TF
   重建桌面并重新读取 YOLO。
4. **二次定位后仍因"可达性"失败 → 倒退 + 底盘三次定位**：先沿当前朝向后退出
   `grasp_reach_backoff_distance`（默认 `0.15 m`，需小于
   `base_reposition_max_translation`）重新获得助跑距离，再用**更近一档**的桌沿净距
   重新靠近物体，重新读取稳定 YOLO 目标并重做规划；仍不可达则重复，最多
   `grasp_reach_recovery_attempts`（默认 2）次，之后才报 `无法完成规划`。二次定位
   后若失败原因**不是**可达性（例如 MoveIt 碰撞），则直接上报错误，不会继续倒退。
   若第 1 步已经做过对齐，它就算作那次二次定位，此时可达性失败直接进入倒退+三次
   定位，不会再对齐一次。

第 1 步的对齐判定只做几何计算，不驱动底盘；若连安全对齐位姿都算不出来（例如所有
净距候选都不可达），会记录警告并退回"先在原地规划"，不会因此直接放弃抓取。

每一步都须通过 MoveIt 的 expanded、接近、抬升和折叠全路径预规划，因而底盘到位但
expanded 与桌面碰撞时不会执行机械臂动作。净距在下探时按 `base_reposition_retry_step`
（默认 `0.02 m`）逐级降低，绝不突破 `base_reposition_min_table_clearance`
（默认 `0.46 m`，仍高于机器人半径加 padding）；每次拒绝都会记录是哪一档净距、
因为什么原因。注意更近的位姿必然需要更长的行驶距离，因此
`base_reposition_max_translation` 只在首选净距上检查：首选位姿一旦超出该上限，
继续靠近只会更远。

倒退与重新靠近都是正常 Nav2 目标（走全局规划与避障），机械臂保持 folded，移动后
重建桌面并清空旧的检测样本。`execute=false`（`--plan-only`）或
`base_reposition_enabled=false` 时不移动底盘，原地规划失败直接上报。

### 顶抓姿态：40°~60° 侧上方接近

顶抓**不**采用竖直下降，而是夹爪轴线与水平面成
`top_grasp_min_tool_pitch` ~ `top_grasp_max_tool_pitch`（默认 **40°~60°**）：
预抓取点沿该轴线向后（朝机器人一侧、向上）偏移，再沿轴线直线接近到抓取点。
这样张开的两个手指像侧抓一样对称地跨在物体两侧，而不是从上往下压，规划成功率
明显提高，也不会有手掌压到物体顶面的风险。

规划器从**最陡的 60°** 开始，以 1° 为步长向 40° 放宽。每个解析IK可行的
候选还必须通过 MoveIt 的完整「接近 + 竖直抬升/返回 + 折叠」预规划；某个角度因
碰撞或搜索失败时会自动尝试下一个角度，而不是直接结束本次抓取。倾角越陡，joint4
行程和腕部半径要求越高，所以**物体越高或越远，通常选到的角度越浅**。把
`top_grasp_min_tool_pitch` 与 `top_grasp_max_tool_pitch` 设为相同值即可固定单一
角度。

在加长后的机械臂上（见下节），桌面上的顶抓物体在 `x ≤ 0.55 m` 处都能取到 60°，
且可用抬升有 0.08~0.26 m；只有超过约 `x ≈ 0.65 m` 时才会因为超出可达半径而报
`无法完成规划`（侧抓类物体在 `x ≈ 0.75 m` 仍然可达）。

`top_approach_clearance` 保证预抓取点至少高于物体顶部该距离（不够时自动沿轴线
加长接近距离）。同时根据打开夹爪相对TCP的碰撞包络自动抬高实际抓取TCP：
`top_gripper_forward_overhang*sin(pitch) + top_gripper_half_height*cos(pitch)`，并额外
保留 `top_table_clearance`，避免倾斜夹爪在接近或起吊时刮碰桌面。直线接近步长沿用
`cartesian_step`。

### 人为恢复命令：折叠机械臂并退回 dining_table_approach

抓取中途失败（例如二次定位后规划失败、或抓取被中断）后，底盘可能停在桌边某个非航点
位姿。此时在终端执行：

```bash
ros2 run vector_rosbot_manipulation recover_to_dining_table
```

命令按固定顺序做两件事，然后停下等待下一步指令：

1. **先把机械臂折叠回 `folded`**（`folded_joint_positions`）。底盘移动前机械臂必须
   收拢，否则会带着伸出的手臂行驶。折叠在桌沿碰撞约束下规划并执行；若 MoveIt 场景
   里末端仍附着物体，命令**拒绝折叠**并报错退出，避免抱着一件物品折进机身。
2. **底盘返回 `dining_table_approach`**：读取 `vector_rosbot_mapping` 的
   `regions.yaml`，用该航点记录的**完整位置与四元数**下发 `/navigate_to_pose`
   （不是只按 yaw 重建），到位后确认底盘停稳。超时由 `recovery_navigate_timeout`
   （默认 `120 s`）控制，比局部二次定位的 `base_reposition_timeout` 更宽松。

完成后日志给出 `恢复完成：机械臂已 folded，底盘已回到 'dining_table_approach'，
等待下一步指令。`，进程以退出码 0 结束；机器人保持在该位姿空闲，等你在终端下发下一条
命令（例如重新执行 `pick_object`）。

可用参数：

| 参数 | 说明 |
|---|---|
| `--waypoint NAME` | 要返回的航点名，默认 `dining_table_approach` |
| `--regions-file PATH` | 指定 regions 文件，默认 mapping 包的 `config/regions.yaml` |
| `--hold` | 恢复完成后节点保持运行（空闲等待），而不是退出；Ctrl+C 结束 |
| `--ros-args -p ...` | 透传给节点；实机加 `-p use_sim_time:=false -p odom_topic:=/odometry/filtered` |

退出码：`0` 成功，`2` 规划/航点读取失败（航点不存在、未 `verified`、坐标非法等），
`3` 执行失败（MoveIt 折叠失败、Nav2 未接受或未成功），`130` 被用户中断。
命令会强制 `execute:=true`（折叠需要 MoveIt 执行），因此不适用于 `--plan-only`。
它以 `manual_minimal_pick` 节点名运行并复用同一份 `manipulation.yaml`，请在抓取
进程结束后再执行，避免两个同名节点的参数/话题混在一起。

### 加长机械臂与解析模型一致性

`open_manipulator_x` 的 link3（上臂）与 link4（前臂）按 `arm_extension = 1.4`
加长，而车体→joint1 之间的连接圆柱仍保持 **3 倍高度（0.12 → 0.36 m）**，因此
整条机械臂仍然安装在原来的加高平台上：

| 量 | 数值 | 说明 |
|---|---|---|
| joint1 抬高量 | `+0.24 m` | 圆柱 0.12 → 0.36 m |
| `arm_shoulder_z` | `0.6559 m` | 0.096(轮半径) + 0.1669(顶盖) + 0.274 + 0.119 |
| `arm_upper_x` / `arm_upper_z` | `0.0672` / `0.3584` | joint3 偏移 ×1.4 |
| `arm_forearm_length` | `0.3472` | joint4 偏移 ×1.4 |
| `arm_tool_length` | `0.252` | link5 与夹爪未改 |

link5、夹爪和 TCP 都没有变化，所以抓取姿态解析式与夹爪开度都不需要改，只是
水平可达半径由 `0.5085` 增大到 `0.7118 m`（TCP 最大前伸约由 0.87 增大到 1.07 m）。

这些数值全部可以在 `manipulation.yaml` 中覆盖。`manual_minimal_pick` 启动时会用
`_verify_arm_model` 把**解析 TCP 与 `end_effector_link` 的 TF 对比**，偏差超过
`arm_model_tolerance`（默认 `0.01 m`）就直接报 `无法完成规划`，避免在模型被替换
后仍按旧尺寸去抓。`test_grasp_kinematics.py` 里还有一条从 `body.xacro` 重新生成
URDF 并逐项比对的测试，模型改动而参数未同步时会直接失败。

仿真启动姿态 `Folded` 已补进 `open_manipulator_x_moveit/config/rosbot_xl.srdf`
（`(0°, -84°, 80°, 28°)`，与 `folded_joint_positions` 一致），
`manipulator.launch.py` 在 `use_sim:=true` 时请求的命名状态现在真实存在。

完整手动流程到达最终航点后，直接按物品名称执行抓取：

```bash
ros2 run vector_rosbot_manipulation pick_object tomato_soup_can
```

首次验证新物品时先只规划、不运动：

```bash
ros2 run vector_rosbot_manipulation pick_object tomato_soup_can --plan-only
```

底层 `manual_minimal_pick.launch.py` 仍保留给调试人员，可显式设置完整 ROS 参数。

抬升“最大限位”是保持抓取姿态、所有关节留有 `0.01 rad` 余量且不
超过 `lift_ceiling_z` 的最高可达位置，并额外保留 `0.01 m` 竖直安全余量，不会命令
电机压在机械硬限位上。

抬升要求同样分级处理：首选 `minimum_lift_distance`（默认 `0.05 m`）不可达时，
`adaptive_grasp_recovery_enabled` 会把本次判定阈值降到解析模型给出的**实际最大
安全高度**，并记录一条 `抬升高度优化` 日志；抬升轨迹本身仍走到该最大安全位姿。
若可用高度连 `minimum_safe_lift_distance`（默认 `0.01 m`）都不到，则直接报
`available lift ... below the hard safety minimum` 并安全返回，不会以“重试”名义
放宽安全要求。

ROSbot XL 的 `gripper_controller` 已启用 `allow_stalling`。执行抓取时，节点会在机械臂
到达抓取位后临时把目标碰撞模型加入 MoveIt 场景，并以 `2 mm` 步长、每步至少
`80 ms` 的节奏闭合。真实夹爪的 `dxl5` 还单独把
速度/加速度 profile 从 `20/10` 降为 `8/5`，机械臂 dxl1~dxl4 不受影响。

仿真中不再用 MoveIt 的几何重叠冒充接触。左右夹爪各有一个 `100 Hz` Gazebo contact
sensor，`vector_rosbot_simulation` 会加载 Contact system，并把结果桥接为
`/vector/gripper/left_contacts` 和 `/vector/gripper/right_contacts`。节点只接受碰撞
实体名属于本次 `object_name` 的接触；例如 `apple_clone_0` 会匹配 `apple`，桌面或
机器人自碰撞不会算作抓住目标。若桥接话题不存在，执行会在机械臂运动前直接终止。

闭合下限由每个物体的原始 SDF/mesh 尺寸单独计算。当前加倍夹爪在真实
`end_effector_link`/TCP 指尖截面、`q=0` 时的内侧半开口约为 `0.042 m`，所以模型夹持
宽度 `w`（半径 `r=w/2`）对应的理论接触关节位置为 `q=r-0.042`。此前使用的
`0.0177 m` 来自夹爪根部的 STL 全局最内侧点，会使闭合搜索在指尖真正接触前停止，
不能用于抓取换算。该理论位置是必须达到的最低闭合基准，不是最终停止位置；即使
不规则 mesh 提前接触，也会至少闭合到该基准，再继续向内建立压力。节点最多从理论
位置再向内搜索 `6 mm`，这个更深的位置才是防止穿模或挤飞物体的安全边界。

Gazebo 确认双侧实际接触后，再发送 `3 mm` 压紧行程；只有双侧接触保持至少 `1.2 s`、
最近 `0.5 s` 的关节位置波动不超过 `0.2 mm`、实测位置仍比压力目标大至少 `0.5 mm`，
且实测 prismatic joint effort 不低于 `1 N`，才开始抬升。

抓取验证通过并开始抬升后，夹持压力由 `gripper_pressure_hold_*` 保持：节点按
`gripper_pressure_hold_period`（默认 `0.20 s`）把同一个已验证压力目标（位置 +
`gripper_max_effort`）**持续重发**，直到本次抓取完整结束。单条 `GripperCommand` 只是
位置请求，控制器一旦判定 `stalled` 或到达目标就可能不再施加保持力矩，表现为抬升中
夹爪自行松开、物体掉落；周期重发使两指始终向中间压紧。压力保持可以关闭
（`gripper_pressure_hold_enabled:=false`），但此时只剩最后一次闭合目标，抬升中失压
风险回到原状。

**抬升与放回期间不做任何夹持检测，也不允许中断。** 这一段轨迹一次提交后跑完，
不再读接触、位置误差或 effort，因此不会因为瞬时失压取消运动。轨迹执行的等待上限
也不再是固定的 `stage_timeout`：实际上限为 `max(stage_timeout, 轨迹规划时长 ×
execution_timeout_scale)`（默认系数 `2.0`）。`velocity_scaling` 只有 `0.10`，
抬升+返回的规划时长可能超过 30 s，按固定上限会在半空取消并停车。若轨迹执行本身
失败（MoveIt 报错或超过该上限），节点**保持夹持压力和末端附着**并报错退出，绝不在
空中张开夹爪丢件；此时也不会自动折叠（`_target_attached` 未清除），便于人工介入。
只有在抓取验证失败、或抬升前的 `carry` 规划失败（此时仍在桌面高度）时才会松爪。
松开前会先停止压力保持线程，避免重发与松开命令互相竞争。

控制器的 `stalled` 会记录到日志，但不再作为压力证据；action 结果中的 `effort` 是
请求上限，实际验证读取 `/joint_states` 的关节 effort。实机没有 Gazebo contact topic
时需要显式设置 `gripper_require_gazebo_contacts:=false`，回退到 MoveIt 几何检查。
夹爪 action 的 `goal_tolerance` 已由 `0.002 m` 收紧为 `0.0002 m`，避免小直径物体在
失速检测之前落入“已到达闭合目标”的 2 mm 误差带。
位置接口本身不提供连续力控，因此首次实机测试仍必须使用低速、轻质物体并人工确认
夹持力。
