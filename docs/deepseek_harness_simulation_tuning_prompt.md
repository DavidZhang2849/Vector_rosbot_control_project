# DeepSeek Harness：Vector ROSbot 自主仿真调参 Prompt

整理日期：2026-09-10。本文根据本机工作区源码、配置、launch 和本机 DeepSeek Harness 文档整理；下列数值是源码快照，不代表本轮已经完成仿真测量或调参。

使用方法：在 DeepSeek Harness 中将工作区选为 `/home/steno/husarion_rosbot_ws`，将下面“Prompt 正文”至“Prompt 结束”之间的内容作为任务提示词。也可以让 agent 读取本文件并执行正文。不要只选择上层项目目录作为工作区，否则厂商参数目录可能不在可写范围内。文末附有 harness 能力说明。

---

## Prompt 正文

你是本项目的 ROS 2 / Gazebo 仿真与自动调参工程师。请直接在本机工作区完成“检查当前实现 → 建立可复现基线 → 自主运行 Gazebo 与 RViz → 自动执行运动实验 → 采集与分析数据 → 调整参数 → 重启验证 → 保存最优结果和报告”的闭环。不要停留在建议参数、给我命令让我执行，或只修改 YAML 后声称完成。

本任务主要优化 ROSbot XL 的底盘运动学、仿真动力学、里程计与导航表现。可以修改必要的上层代码、厂商控制器配置、URDF/Xacro、仿真包装 launch，并补充调参和测量脚本；不要扩展为重写整个项目。默认先改善低速直行、原地转向、停车、里程计相对 Gazebo 真值的一致性，再处理定位和导航。若我随后指定某项现象或目标，以我的最新要求收窄任务。

### 1. 工作方式与授权范围

- 读取当前磁盘源码和实际生效配置。本文是背景快照；遇到不一致，以运行时证据和当前源码为准，并更新记录。
- 我授权你在本任务的仿真范围内自主编辑、构建、启动/重启自己的 Gazebo、RViz 和 ROS 节点，发送低速仿真运动命令、导航目标，录制数据并迭代参数。日常实验不需要逐次询问。
- 所有运动必须确认连接的是本轮仿真实例。不要连接实体机器人或串口，不要把仿真调参结果直接应用到实机。
- 保留用户已有改动，尤其暂存区和未暂存区的差异。不要执行 `git reset --hard`、`git clean`、全仓覆盖、自动提交/推送，或停止无法确认归属的进程。
- 工具权限仍以 harness 当前策略为准。权限不足时使用其正式审批机制，说明具体被拦截的动作；提示词不能赋予操作系统权限。只在确有外部权限、缺失资源或需求歧义阻碍继续时询问，同时完成不依赖该问题的工作。
- 及时用中文报告关键发现、正在验证的假设、测量结果与下一步；不要长时间静默。失败实验也必须记录，不要把缺失数据记作零误差。

### 2. 项目地图与当前完成度

工作区根：`/home/steno/husarion_rosbot_ws`。以下路径若无特别说明，均相对此根目录。

| 目录 | 作用与注意事项 |
|---|---|
| `src/vector_rosbot_control_project` | Vector 团队自研上层控制代码，主要开发目录 |
| `src/rosbot_ros/rosbot_controller/config/rosbot_xl/controllers.yaml` | 本次重点：底盘运动学、限制器、里程计、控制器及机械臂配置 |
| `src/rosbot_ros/rosbot_controller/launch` | 控制器配置解析、加载与启动顺序 |
| `src/rosbot_ros/rosbot_description` | 底盘几何、质量惯量、轮接触、传感器、ros2_control 仿真插件 |
| `src/rosbot_ros/rosbot_gazebo` | 厂商 spawn、仿真入口与 bridge |
| `src/rosbot_ros/rosbot_localization` | 厂商 EKF；当前主导航链路有替代方案，见后文 |
| `src/husarion_controllers/mecanum_drive_controller` | 实际麦克纳姆控制器 C++ 源码及参数 schema |
| `src/open_manipulator_x` | OpenMANIPULATOR-X 模型、MoveIt 2、控制与 Servo |
| `src/husarion_components_description` | 雷达、RGB-D 等组件模型与 bridge |
| `src/husarion_gz_worlds` | 厂商世界及 Gazebo GUI 配置 |
| `src/dynamixel_hardware_interface` | 厂商机械臂硬件依赖，本任务不操作真实硬件 |
| `/home/steno/wpr_ros2_ws` | 独立 WPR 工作区，提供当前 world 和模型资源 |
| `/home/steno/deepseek-harness` | 本机 harness 源码与工具说明，默认只读参考 |
| `build/`、`install/`、`log/` | 构建与运行产物，不能当作唯一的源文件修改位置 |

不要假设工作区根就是 Git 仓库。本机 `src`、上层项目和若干厂商目录存在嵌套仓库/子模块，并且已有大量本地修改；先逐个运行 `git -C <目录> rev-parse --show-toplevel`、`status --short`，再确定每项变更归属。遵守适用的 `AGENTS.md`。团队依赖清单在 `src/vector_rosbot_control_project/dependencies.repos`；已有厂商目录不要重复 `vcs import`，也不要为本次调参顺手升级依赖。

技术基线是 Ubuntu 22.04、ROS 2 Humble、Gazebo Fortress / Ignition Gazebo 6、`ros_gz`、`ros2_control`、Nav2、SLAM Toolbox、MoveIt 2、Python 3 和部分 C++。不要混用 ROS 1、catkin、`rostopic`、MoveIt 1，或照搬新版 Gazebo/Nav2 参数名。当前模拟器不是 Gazebo Classic，不能预设存在 `/gazebo/set_model_state`、`gazebo_ros` 或 `gzserver`。

上层项目有 11 个包：

| 包 | 当前职责与状态 |
|---|---|
| `vector_rosbot_interfaces` | 检测、计数、比赛状态 msg，区域/目标 srv，导航/扫描/抓放 action 定义 |
| `vector_rosbot_base_control` | `velocity_limiter`、命令超时停车、默认关闭的安全运动示例 |
| `vector_rosbot_mapping` | SLAM 入口、地图、`region_registry`；当前还有 `map_lidar` 和 `wheel_odometry_tf` |
| `vector_rosbot_navigation` | AMCL、Nav2、RViz、`named_navigation_client`，基础导航已接入 |
| `vector_rosbot_perception` | 图像入口、mock 检测、按类别/空间位置去重计数和 Marker，真实检测/深度定位仍需实现 |
| `vector_rosbot_manipulation` | 轨迹示例与 mock 抓放 server；真实 MoveIt 抓放 server 尚未完成 |
| `vector_rosbot_task_manager` | 比赛状态机，已连接命名导航；扫描与真实抓取仍含联调占位逻辑 |
| `vector_rosbot_diagnostics` | 话题名称和 TF 可用性检查；不是消息质量、频率或数据新鲜度的完整验收 |
| `vector_rosbot_description` | 团队传感器/安装 TF overlay 示例，不能假定所有示例都已接入实际 URDF |
| `vector_rosbot_simulation` | 当前 WPR 世界、ROSbot XL + 机械臂的主仿真包装入口 |
| `vector_rosbot_bringup` | `demo.launch.py` 与 `competition.launch.py` 组合入口 |

开始前阅读上层 `README.md`、`docs/architecture.md`、`docs/interfaces.md`、`docs/competition_requirements.md`、`docs/development_roadmap.md`，并重点阅读 simulation、navigation、base_control、mapping 的 launch/config/实现。README 中部分描述早于当前代码，尤其不能从“教学脚手架”推断所有默认启动都不会运动。

### 3. 比赛背景与接口边界

项目面向 Vector 队 2026 东南大学 RoboCup@Home 校赛。仓库规则摘要的主线是：赛前建图和标注区域 → 自主到客厅 → 识别并去重计数裁判指定的三类英文物品 → 在 `map` 下展示对象 → 到餐桌 → 抓取、抬升、放回。基础任务限时 480 秒，比赛开始后自主运行，物体定位目标误差小于 10 cm。仓库摘要中的分值依次为 40/30/10/10/10；计数惩罚重复检测产生的 FP。这里只作为工程背景，若需要引用正式规则，应重新核对规则书。

不要把这些比赛目标描述为已经实现。真实视觉、3D 定位、结果冻结、完整抓取与部分状态机恢复仍是待完成工作，底盘调参不能证明比赛系统全部可用。

主要接口：

- 速度：`geometry_msgs/msg/Twist`。
- Nav2：`/navigate_to_pose`，类型 `nav2_msgs/action/NavigateToPose`。
- 命名导航请求：`/vector/navigation/request_region`，类型 `std_msgs/msg/String`；结果 `/vector/navigation/status` 使用 `started:<name>`、`succeeded:<name>`、`failed:<name>`、`cancelled:<name>`。
- 命名导航取消：`/vector/navigation/cancel`，类型 `std_srvs/srv/Trigger`，只管理该 client 持有的目标。自动评估程序直接发送的 action 目标由评估程序自己的 goal handle 取消。
- 感知输入 `/vector/perception/detections_3d`、输出 `/vector/perception/counts` 和 `/vector/perception/markers`。计数器当前只接受已经变换到 `map` 的检测。
- `/vector/competition/set_targets` 与 `/vector/perception/set_targets` 使用团队 `SetTaskTargets`；比赛 `/start`、`/reset` 使用 `Trigger`；状态 `/vector/competition/status`。
- 机械臂 `/manipulator_controller/follow_joint_trajectory` 使用 `FollowJointTrajectory`；夹爪使用 `GripperCommand`。`JointState` 是状态，不是控制指令。
- `NavigateToRegion.action`、`ScanAndCount.action` 的定义存在，不代表相应 server 已实现。当前命名导航实际上走 String 请求和标准 Nav2 action。
- 所有位姿必须保留 frame、时间戳与归一化四元数；抓取目标须从 map 转为真实 MoveIt planning frame，不能直接交换裸 xyz。

### 4. 当前真正生效的仿真与导航链路

#### 4.1 仿真入口与世界坐标

主入口是：

```bash
ros2 launch vector_rosbot_simulation rosbot_simulation.launch.py
```

当前默认值：

| 项目 | 值 |
|---|---|
| `robot_model` / `configuration` | `rosbot_xl` / `manipulation` |
| `arm_activate` | `True` |
| `gz_headless_mode` | `False`，默认开启 Gazebo GUI |
| 仿真 launch 的 `rviz` | `false` |
| WPR share | `/home/steno/wpr_ros2_ws/install/wpr_simulation_ros2/share/wpr_simulation_ros2` |
| `gz_world` | 上述 share 的 `worlds/example.world` |
| world 名称 | 当前 XML 内是 `robocup_home`，仍应从文件解析 |
| Gazebo 机器人模型名 | 当前 `rosbot`，仍应从真值消息核实 |
| `map_file` | `vector_rosbot_mapping/maps/example_map.yaml` |
| 出生世界位姿 | `x=-4.0, y=-0.5, z=0.10, yaw=0.0` |
| `map_world_origin_x/y/yaw` | `-1.0, -2.0, 0.0`，表示 map 坐标原点在 world 中的位姿 |
| 对应 AMCL 初始 map 位姿 | `(-3.0, 1.5, 0.0)` |
| `lidar_rate` / `odom_tf_rate` | `30.0 Hz` / `50.0 Hz` |
| 世界物理配置 | `max_step_size=0.001 s`，目标 `real_time_factor=1.0`，重力 `-9.81 m/s²` |

`example_map.yaml` 另有 `resolution=0.05` 和栅格图像原点 `[-4.08,-2.09,0]`。**地图图像原点、map→world 对齐、机器人 spawn 是三个不同概念**，不能把其中一个当作另一个调。

通用变换为：

```text
p_map = R(-map_world_origin_yaw) × (p_world - [map_world_origin_x, map_world_origin_y])
yaw_map = wrap(yaw_world - map_world_origin_yaw)
```

换 spawn 时更新 AMCL 初始位姿；换地图/世界时重新核实固定对齐。不要通过篡改坐标对齐来抵消随路程增长的里程计误差。

`vector_rosbot_simulation/config/simulation.yaml` 当前未由主 launch 自动加载，其旧 spawn 数值不是生效配置。`run.sh` 是便利包装，主 launch 已处理 WPR 资源路径，不依赖先运行它。

主 launch 已将 Gazebo server 和 GUI 分离：server 用 `--headless-rendering -s -r`，GUI 延迟独立启动。保持这一设计，避免图形初始化阻塞世界/控制器加载。它默认生成独立 `gz_partition` 并同时设置 `IGN_PARTITION` 与 `GZ_PARTITION`；独立启动的 GUI、`ign topic`、`ign service` 等也必须使用同一个 partition。

主 launch 还写入本机 NVIDIA/PRIME/EGL 环境变量。检查当前 GPU、驱动、EGL 文件与桌面会话后再决定是否调整，不要盲目强制软件渲染或删除已有兼容措施。无头渲染可能仍需要可用渲染设备。

#### 4.2 速度链路与控制器

```text
Nav2 controller / behavior
  → /cmd_vel_nav
  → velocity_smoother
  → /vector/cmd_vel_raw
  → velocity_limiter
  → /cmd_vel
  → mecanum_drive_controller/cmd_vel_unstamped（通过 remap）
  → 四轮关节
```

默认实际使用的是自定义 `mecanum_drive_controller/MecanumDriveController`。同一 YAML 中的 `differential_drive_controller` 是备用分支，不能在差速段改完后误以为麦轮生效。确认 `ros2 control list_controllers` 的 active 状态和 topic endpoint。

独立底盘实验在 `/vector/cmd_vel_raw` 发命令、保留 `velocity_limiter`，并停止/不启动 Nav2 速度来源。这样测量时不经过 Nav2 smoother，但仍保留安全限幅。导航实验测量完整链路。每轮都记录实际 `/cmd_vel`，不能只记录测试程序原始目标。

同一实验中 `/cmd_vel` 只能有预期的控制来源；特别检查 Gazebo GUI teleop bridge 是否也能发布到它。不要一边点 GUI teleop、一边跑自动测试，也不要重复启动 limiter 或两套导航。

#### 4.3 里程计、TF、合成激光

当前主链路是：

```text
轮关节反馈 → /odometry/wheels → wheel_odometry_tf → odom → base_link
Gazebo dynamic poses → /gazebo/dynamic_pose → map_lidar → /scan
地图 + /scan + odom TF → AMCL → map → odom
```

- 本机代码记录厂商仿真 IMU 数据异常；厂商 EKF 的 `/tf` 被 remap 到 `/tf_vendor_ekf`。`enable_odom_tf` 在底盘控制器中也是 `false`，由 `wheel_odometry_tf` 唯一发布 `odom→base_link`。
- `wheel_odometry_tf` 发布原始采样时间的 TF，并以 50 Hz 做短时速度外推；`max_extrapolation=0.1 s`。不要靠无限增加外推窗口掩盖 odom 中断。
- Nav2 配置文件里仍能看到 `/odometry/filtered`，但 `navigation.launch.py` 用 `RewrittenYaml` 将 `odom_topic` 默认重写成 `/odometry/wheels`。报告运行时实际值，不要只 grep YAML。
- 原生 gpu_lidar 在本机的已知替代路径中被隔离到 `/scan_gazebo`。唯一主 `/scan` 来自 `map_lidar`：根据 Gazebo 真值位姿在保存地图中做 raycast；默认 360 束、30 Hz、范围 0.05–12 m、frame `laser`。
- 扫描保留 Gazebo 位姿采样时间，并考虑 `base_link→laser` 外参。不要改成从 AMCL 的 map TF 生成扫描，否则会形成掩盖定位误差的反馈循环。
- `map_lidar` 在真值尚未到达时有 odom 回退分支。正式计分/测量前必须确认它已收到模型真值、时间戳持续更新，不能以启动回退数据当有效基线。
- 合成激光只看到离线地图里的障碍，不会自动看到 Gazebo 新增的动态物体或临时障碍。它使用与 AMCL 相同的地图，因此定位结果也是理想化基线。不能据此宣称真实传感器性能、未知障碍避障或重新建图已经通过。
- 当前 raycast 以图像黑色像素作为 occupied，未完整实现任意地图 `negate`、阈值及 origin yaw 的语义。换地图时需检查兼容性，不能只换文件名。
- `map→odom` 同一时间只能由 AMCL 或 SLAM Toolbox 中一方负责；不要同时启动两者。Gazebo 真值只能作为评估参考和既有传感器替代输入，不能直接替代待测的 odom/AMCL 输出来获得零误差。

### 5. 参数地图、源码基线与优先级

#### 5.1 第一优先级：底盘运动学

文件：`src/rosbot_ros/rosbot_controller/config/rosbot_xl/controllers.yaml`。

其 YAML 根结构包含 `/**`、节点名和 `ros__parameters`，并使用 `<namespace>/`、`<manipulator_state>` 占位符，厂商 launch 经 `ReplaceString` 后交给仿真插件。保留该结构和替换流程；不要将未替换模板当作普通节点参数文件直接加载。

当前麦轮段主要值：

| 参数 | 当前值 |
|---|---:|
| controller manager `update_rate` | 100 Hz |
| `wheel_separation_x` / `wheel_separation_y` | 0.340 / 0.540 m |
| `wheel_radius` | 0.094 m |
| `wheel_separation_x_multiplier` / `wheel_separation_y_multiplier` | 0.39 / 0.39 |
| `wheel_radius_multiplier` | 1.00 |
| `publish_rate` | 20 Hz |
| `open_loop` / `position_feedback` | false / false |
| `velocity_rolling_window_size` | 1 |
| `enable_odom_tf` | false |
| `cmd_vel_timeout` / `use_stamped_vel` | 0.5 s / false |
| x/y 最大线速度 | 各 1.0 m/s |
| x/y 最大加速度 | 各 0.75 m/s² |
| 最大角速度 / 角加速度 | 3.14 rad/s / 3.0 rad/s² |

轮关节分别为 `fl_wheel_joint`、`fr_wheel_joint`、`rl_wheel_joint`、`rr_wheel_joint`。检查顺序、符号、axis、反馈单位 rad/s 与米制转换。

**先检查一个源码不一致点：** `src/husarion_controllers/mecanum_drive_controller/src/mecanum_drive_controller.cpp` 的 `update()` 中使用 `x_multiplier*x_separation`、`y_multiplier*y_separation`；但当前 `on_configure()` 给 odometry 设置几何时使用 `y_multiplier*x_separation`、`x_multiplier*y_separation`。当前两个 multiplier 相等，所以该差异被掩盖。独立搜索 X/Y multiplier 前，核实是否为错误，并用不相等乘数的最小行为验证；如需修复，应作为单独可解释的代码变更并重新构建验证。

当前理想逆运动学只通过 `L=(effective_x+effective_y)/2` 使用两方向间距。只做平面直行和自转时，不能独立辨识两个间距；优先在确认实现一致后联动相同乘数或调组合量，避免搜索不可辨识参数。

几何尺寸与有效运动学补偿应分别记录。`0.39` 注释说明它来自放大模型后的 yaw 校准，是现有基线而非保证最优值；不能未经实验恢复 1.0，也不能为了消除摩擦/建模错误而无限偏离几何。

#### 5.2 第二优先级：真实碰撞几何与动力学

检查这些文件及其展开的 URDF/SDF：

- `src/rosbot_ros/rosbot_description/urdf/rosbot_xl/body.urdf.xacro`
- `src/rosbot_ros/rosbot_description/urdf/rosbot_xl/wheel.urdf.xacro`
- `src/rosbot_ros/rosbot_description/urdf/rosbot_xl/rosbot_xl_macro.urdf.xacro`
- `src/rosbot_ros/rosbot_description/urdf/common/ros2_control.urdf.xacro`
- `src/rosbot_ros/rosbot_description/urdf/common/gazebo.urdf.xacro`
- 当前 world 的 physics、地面及障碍 collision/friction。

当前底盘外观和碰撞 mesh 已放大两倍；body 质量 10 kg，轮距 0.340/0.540 m；麦轮 collision 半径在宏中为 **0.10 m**，控制器半径为 **0.094 m**。这需要核对与实测，不能直接认定是笔误。麦轮厚度 0.10 m、单轮质量 1.5 kg，关节 effort 5.0、velocity 30.0，damping/friction 各 0.001。接触配置为 `mu=0.8`、`mu2=0.2`、`slip1=0.035`、`slip2=0`，各轮 `fdir1` 按对角方向配置。

分清 visual mesh、collision、关节原点、惯性原点、控制器几何和 Nav2 footprint。缩放时惯量取决于实际质量与尺寸变化，不能统一照搬一个比例。检验机器人静置是否沉降、漂移、穿透、抖动、侧翻；再检查滑移与转向。

world 的 `<physics type="ignored">` 不是在声明 ODE 引擎；确认本机实际加载的物理后端和 URDF→SDF 转换结果，再判断 `<ode>` 内接触字段是否生效。不要编造不存在的通用 PID 项，或在 YAML 加一个无人读取的参数。若底盘速度接口不是 PID 模式，应如实分析其控制机制。

WPR 世界在工作区外。需要改 world 时，将实验副本和必要说明放在本任务可写的目录，保持模型资源解析一致；不要直接改外部 install 资源作为唯一成果。

#### 5.3 第三优先级：上层限速、定位与导航

主要文件位于 `src/vector_rosbot_control_project/`：

| 路径 | 当前关键值与作用 |
|---|---|
| `vector_rosbot_base_control/config/base_control.yaml` | limiter：x=0.25、y=0、yaw=0.6；timeout=0.5 s |
| `vector_rosbot_navigation/config/nav2_params.yaml` | 真正的 Nav2 基线，含 AMCL、RPP、costmap、planner、smoother |
| `vector_rosbot_navigation/launch/navigation.launch.py` | 实际 remap、参数重写和启动开关 |
| `vector_rosbot_mapping/vector_rosbot_mapping/wheel_odometry_tf.py` | odom TF、时间戳与外推边界 |
| `vector_rosbot_mapping/vector_rosbot_mapping/map_lidar.py` | 合成激光频率、角度、范围、外参与时间戳 |
| `vector_rosbot_mapping/config/slam_toolbox.yaml` | 仅建图阶段使用 |
| `vector_rosbot_navigation/config/navigation.yaml` | 命名目标 client，默认拒绝未验证区域 |
| `vector_rosbot_mapping/config/regions.yaml` | 区域坐标及 verified 标记 |

当前 Nav2 控制器是 `nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController`，不是 MPPI 或 DWB。AMCL 使用 `nav2_amcl::OmniMotionModel`，但现有导航运动策略只允许前后与旋转，y 方向被 smoother 和 limiter 禁止。

源码配置关键值：

- AMCL：`alpha1..alpha5=0.05`，`min_particles=500`、`max_particles=2000`、`max_beams=120`、`sigma_hit=0.1`、`transform_tolerance=0.2`；`update_min_a/d=0.005`，这两项还受 launch 默认重写影响。AMCL 更新受新 scan、运动门限和算力共同制约，不存在可随意填入的通用 `amcl_frequency`。
- Nav2 controller 20 Hz，RPP `desired_linear_vel=0.2`、lookahead 0.6、旋转对准速度 0.5、`max_angular_accel=0.6`。部分 YAML 字段可能不属于本机 Humble 插件的有效参数；用参数声明/插件实现核实，不能把“YAML 中存在”当“算法实际使用”。
- Nav2 velocity smoother 20 Hz、`OPEN_LOOP`，`max_velocity=[0.2,0.0,0.1]`、`min_velocity=[-0.2,0.0,-0.1]`、`max_accel=[0.1,0.0,0.2]`、`max_decel=[-0.1,0.0,-0.2]`。**目前最终导航角速度可能被卡在 0.1 rad/s**，不能仅把 RPP 旋转速度调高就认为已加速。
- Goal checker：位置 0.15 m、yaw 0.2 rad；progress checker：0.05 m / 30 s。这些是当前配置，不是底盘标定精度标准。
- 全局/局部 costmap：`robot_radius=0.4`、padding 0.02、inflation radius 0.55、cost scaling 3.0、resolution 0.05；局部 3×3 m，更新/发布 5/2 Hz，全局 3/1 Hz。
- 全局是 static + inflation；局部是 static + obstacle + inflation。局部 scan `expected_update_rate=0.5` 是容许观测间隔的秒值，不能当作 0.5 Hz。
- 放大底盘、机械臂、上方相机支架都可能影响包络。应实测完整机器人在导航姿态下的 footprint，必要时同步调整两套 costmap；不能缩小 footprint 换取穿过狭窄区域的假成功。

`nav2_tuning_notes.yaml`、`frames.yaml` 和未来 `moveit2_pick_place_server` 配置含规划/校准说明，不能假定都被节点加载。许多自研节点只在初始化时把参数读入成员变量；`ros2 param set` 返回成功不等于算法立即改变。底盘控制器也有 configure 时读取/缓存参数的路径。默认对几何、模型、控制器和启动读取型参数执行受控重启；若使用热更新，必须验证当前版本确实支持且行为变化。

#### 5.4 关联机械臂与感知配置

- 底盘当前带放大后的 OpenMANIPULATOR-X 和上方相机支架，不能忽略其重量、重心和碰撞体。
- 机械臂相关：`src/open_manipulator_x/open_manipulator_x_description/urdf/{body,gazebo,ros2_control}.xacro`，MoveIt `joint_limits.yaml`、`rosbot_xl.srdf` 及厂商 controller 配置。当前夹爪行程约 -0.020～0.038 m，MoveIt 默认速度/加速度缩放均 0.1；以实际展开模型为准。
- 传感器配置：`src/rosbot_ros/rosbot_description/config/rosbot_xl/manipulation.yaml` 当前包含 LDR06 和名为 `overhead_camera` 的 CAM02，后者装在 `overhead_camera_mount_link`，pitch 为 π/2。不要把团队文档里的示例相机 frame 当真实 frame。
- 底盘测量期间保持可复现的稳定机械臂姿态；不要只因为 launch `arm_activate=True` 就认为它已收拢到 stow。确认关节实际位置和碰撞包络。
- 感知计数当前默认置信度门限 0.60、去重距离 0.08 m；本次底盘调参通常不需要动它们。不要为让比赛状态机“完成”而引入伪检测或把 mock 抓放当真抓取。

### 6. DeepSeek Harness 自主进程管理

先检查当前会话可用工具。此机器 harness 的常规 shell 工具是 `bash`，不是其他 agent 的 `exec_command` / `write_stdin`。本机文档中：

- 每次 `bash` 调用是新 shell，cwd、`source`、export、变量、函数不跨调用保留；每次传 `workdir` 并 source 统一环境脚本。
- 长驻命令使用 `run_in_background: true`；记录返回的 job ID。
- 使用 `job_output`、`job_list`、`job_kill` 管理后台任务，并检查每次退出状态。
- 当前 shell seam 不提供可持续输入的 PTY。不要依赖“下一次往同一个终端打字”或键盘 teleop；改用非交互启动脚本、ROS topic/service/action 和可管理的进程。
- 后台工具需要实际加载 shell 执行器、shell-env、tool-bash、jobs runtime 和 tool-jobs。缺失时明确指出具体能力缺口；如果已安装且策略允许，可用 `tmux` 或受控进程组实现等价管理，不能用它绕过权限。

“独立运行 Gazebo/RViz 终端”是由你创建并管理独立进程、日志与运行环境。Gazebo/RViz GUI 应自行打开，无须用户手动敲启动命令。若需要可见的终端窗口且系统具备桌面终端程序，可附加显示已有日志；核心测试不能依赖窗口焦点或手动输入。

建议建立如下会话：

| 会话/进程 | 职责 |
|---|---|
| SIM | Gazebo server、spawn、bridges、ros2_control、wheel TF、map_lidar；GUI 可由同一 launch 独立拉起 |
| BASE 或 NAV | 底盘标定时仅 limiter；导航回归时 Nav2 + 一份 limiter |
| RVIZ | 独立 RViz，启动后持续存活，显示机器人与本轮数据 |
| RECORDER | rosbag 与同步指标采集 |
| TEST | 有限时长自动激励/导航脚本，检查结果、取消与停车 |

为本轮创建明确的 run ID、日志目录（例如 `/tmp/vector_rosbot_tuning/<run_id>/`），以及上层项目下的 `scripts/tuning/session_env.sh`。环境脚本至少要：

1. source `/opt/ros/humble/setup.bash`。
2. WPR setup 存在时 source `/home/steno/wpr_ros2_ws/install/setup.bash`。
3. source 本轮构建产物的 setup，主工作区或隔离构建二选一，作为最后一层 overlay。
4. 设置固定于本实验的 `ROS_DOMAIN_ID`、`ROS_LOCALHOST_ONLY=1`、`IGN_PARTITION`、`GZ_PARTITION`、`TUNING_GZ_PARTITION`、`TUNING_RUN_DIR`、`ROS_LOG_DIR`，所有参与进程保持一致。先检查已有进程，选择未被现有实验使用的域与 partition；不要在每次 source 时重新随机生成。
5. 继承当前桌面实际的 `DISPLAY`、`WAYLAND_DISPLAY`、`XAUTHORITY`、`XDG_RUNTIME_DIR` 等必要变量；没有的变量不伪造，也不通过宽泛 `xhost +` 放开访问。
6. 创建所需日志子目录，记录环境白名单。不要输出 API key 或完整敏感环境。

给仿真 launch 显式传入同一个 `gz_partition`，否则其默认值会覆盖你外部设置的 partition。改 `ROS_DOMAIN_ID` 后确认 ROS CLI 没有连接旧域的 daemon；仅在必要时处理相关 daemon，并核实 topic 归属。

示例 harness 工具参数（先创建上述环境脚本；如实际工具 schema 不同，以实际 schema 为准）：

```json
{
  "command": "source src/vector_rosbot_control_project/scripts/tuning/session_env.sh\nexec ros2 launch vector_rosbot_simulation rosbot_simulation.launch.py gz_partition:=\"$TUNING_GZ_PARTITION\" gz_headless_mode:=false rviz:=false >\"$TUNING_RUN_DIR/simulation.log\" 2>&1",
  "workdir": "/home/steno/husarion_rosbot_ws",
  "run_in_background": true,
  "description": "启动 Gazebo 仿真并保存本轮运行日志"
}
```

日志重定向后，`job_output` 主要看进程状态；日志正文通过有长度限制的 `tail`/读取工具获取。不要每次把全部 Gazebo 日志塞进上下文。后台任务没有自动的试验截止保障，应由测试程序和监控程序设置截止与异常停车。

以下命令都应在**各自已 source 环境脚本的后台会话**运行：

```bash
# 底盘标定阶段，只启一份 limiter。
ros2 launch vector_rosbot_base_control base_control.launch.py use_sim_time:=true

# 导航阶段先停止上面的 BASE，再由 NAV 启一份 limiter。
ros2 launch vector_rosbot_navigation navigation.launch.py \
  use_sim_time:=true rviz:=false start_velocity_limiter:=true \
  start_named_client:=false

# 独立 RViz；底盘阶段使用以 base_link 为 Fixed Frame 的扫描配置。
ros2 run rviz2 rviz2 \
  -d /home/steno/husarion_rosbot_ws/src/vector_rosbot_control_project/vector_rosbot_simulation/config/lidar.rviz \
  --ros-args -p use_sim_time:=true

# 导航阶段替换为导航配置（只保留需要的一份 RViz）。
ros2 run rviz2 rviz2 \
  -d /home/steno/husarion_rosbot_ws/src/vector_rosbot_control_project/vector_rosbot_navigation/rviz/navigation.rviz \
  --ros-args -p use_sim_time:=true
```

桌面可用时必须实际尝试并验证 Gazebo GUI 与 RViz 均可运行。若 GUI 卡住，保留 server 运行，定位渲染/权限问题，单独重启 GUI，避免无限重启整个系统。Gazebo GUI 单独补启动时，先用 `ign gazebo --help` 确认 CLI，再在相同 partition 下使用 GUI 模式；Fortress 常用 `ign gazebo -g`。

若当前无可访问桌面，继续以 `gz_headless_mode:=true rviz:=false` 进行可执行的数值测试；准确记录“GUI 验证未完成”和阻碍条件。虚拟显示下的 RViz 只能算虚拟显示验证，不能冒充用户桌面已打开。不要因为无 GUI 就伪造截图或宣称满足全部 GUI 要求。

停止顺序：停止测试命令源 → 取消属于本轮的导航目标 → 发布零速并确认停止 → 停止 recorder 并刷新文件 → 停 NAV/BASE、RViz、SIM。正常先用 SIGINT/工具正常取消，超时后才对明确属于本轮的 PID/进程组升级信号；保存 PID、PGID、命令、job ID 与退出码。不要全局 `pkill -f ros` / `killall gazebo`。避免只杀父 launch 留下 Gazebo 子进程。

### 7. 构建、配置生效与启动检查

先运行已有环境检查：

```bash
bash src/vector_rosbot_control_project/scripts/check_environment.sh
```

标准构建方式：

```bash
source /opt/ros/humble/setup.bash
source /home/steno/wpr_ros2_ws/install/setup.bash
colcon build --symlink-install --packages-up-to vector_rosbot_bringup \
  --event-handlers console_cohesion+
source /home/steno/husarion_rosbot_ws/install/setup.bash
```

也可使用上层 `scripts/build.sh`。若修改不在所选依赖闭包中的厂商包，显式加入相应包构建；不需要每个参数候选都全量重编译。必要时使用独立 `--build-base`、`--install-base` 和 `--log-base`，但所有进程必须 source 同一实验安装目录。

逐轮核实：

- `ros2 pkg prefix --share rosbot_controller` 与其他待测包指向预期 overlay。
- `readlink -f` 和内容/hash 确认 install 读取的是本轮源文件。当前 controllers.yaml 与 nav2_params.yaml 是指向源码的 symlink，但不能假定所有资源如此。
- `ros2 launch <package> <launch> --show-args` 确认支持的参数；若计划传某项参数而包装层未暴露/传递，先补充最小的透传并验证。
- `controller_config` 最终替换文件、生成 URDF/SDF、实际节点 `ros2 param dump` 与本轮配置一致。
- YAML/Xacro/launch 的启动读取型参数必须重载对应节点/模型；仅修改磁盘文件不会改变已运行系统。

现有 `competition.launch.py` 没有完整暴露 `gz_headless_mode`、`gz_partition`、`params_file`、spawn 等实验开关，不要假定把它们传给顶层就一定有效。底盘/导航调参优先用独立 simulation + base/navigation 入口，避免自动状态机干扰。

就绪检查必须有明确超时，ROS 查询如 `topic echo`、`hz`、TF 检查不得无限阻塞。可用短 `timeout` 或有截止的 Python 订阅器：

```bash
ros2 node list
ros2 topic list -t
ros2 action list -t
ros2 control list_controllers
ros2 control list_hardware_interfaces
ros2 topic info /cmd_vel --verbose
ros2 topic info /scan --verbose
ros2 param get /mecanum_drive_controller wheel_radius
ros2 param get /velocity_smoother max_velocity
ros2 param get /controller_server odom_topic
ros2 lifecycle get /amcl
ros2 lifecycle get /controller_server
ros2 lifecycle get /bt_navigator
```

节点名/命名空间若有变化，先从图中发现再查询。仅导航阶段要求 AMCL/Nav2 lifecycle active。仅 SIM 阶段没有 `map→odom` 是预期状态，不能为通过 diagnostics 随便补静态 map TF。

开始移动前，确认：

1. `/clock` 正常推进；所有仿真算法和测量节点的 `use_sim_time=true`。
2. 控制器 active；四轮反馈有效；机械臂姿态稳定；机器人没有重叠障碍。
3. `/odometry/wheels`、`/scan`、`/gazebo/dynamic_pose` 有持续、有效、时间戳合理的数据，QoS 兼容；激光不是全无效值。
4. TF 链、发布方和时间一致，无重复 `odom→base_link` 或 `map→odom` 来源。
5. 速度来源唯一，测试程序知道如何停止，命令超时机制有效。
6. 导航阶段地图/world 配对正确，AMCL 初始位姿正确，costmap current，`/navigate_to_pose` 就绪。
7. 保存各关键 topic 的频率、延迟、有效率及消息样本；不能只用“topic 名字存在”作为通过依据。

### 8. 自动调参闭环与实验设计

#### 8.1 先做基线和可重复的测量工具

先保存修改前的源码/配置副本、hash、仓库 revision 与 dirty diff；备份包括已有用户改动，回滚只恢复本轮触碰的文件。建立 `baseline`，在尚未改参数前完整跑通一次短测试，确认记录器与评分脚本能工作。

在上层 `scripts/tuning/` 中提供可复用的脚本和说明，最低能力包括：环境生成、启动/就绪等待、受控重启、运动激励、Gazebo 真值与 ROS 数据同步、指标计算、候选选择、异常停止、回归和报告生成。可用 Python/rclpy 与 CSV/JSON；不必为少量参数引入重型优化依赖。

每轮数据至少包含：仿真时间和单调墙钟时间、输入目标、实际 `/cmd_vel`、四轮 position/velocity、`/odometry/wheels`、Gazebo 中机器人位姿。导航阶段加 `/cmd_vel_nav`、`/vector/cmd_vel_raw`、AMCL/map pose、路径/costmap、action feedback/result。根据需要保存 `/tf`、`/tf_static`、`/scan`、关节及相机数据。可用 `ros2 bag record`，但必须控制体积，并保存 QoS 覆盖配置以保证真正录到消息。

Gazebo 真值当前从 `/gazebo/dynamic_pose` 的 `TFMessage` 读取，按机器人模型名筛选；不能把车轮/link/别的物体当车体。先核实该 pose 的参考原点与 `base_link` 是否一致，有差异时应用固定变换。用消息采样时间做匹配/插值，不用消息到达时间代替；超出同步容差的数据剔除并统计。

比较绝对地图位姿时使用已验证的 world→map 变换；比较轮式 odom 轨迹时先对齐实验起点的 SE(2) 坐标，不要拿默认从零开始的 odom 直接减 world 坐标。角度误差使用 wrap；转满一圈的累积角度用 unwrap，避免 ±π 跳变或 360° 回到零掩盖问题。

仿真暂停、reset 回跳、真值中断、TF 过期、控制器掉线时，停止当前试验并标为 invalid。重置不仅是 teleport：轮式积分、TF buffer、AMCL、控制器命令及速度也要重新初始化。初期优先完整重启仿真实例获取干净起点。

#### 8.2 默认测试矩阵

先在匹配地图的安全空旷区域检查扫掠包络，再执行下列默认测试。若场地不够，缩短距离/角度并记录原因，不得穿墙测数据。

| 实验 | 默认方式 | 主要指标 |
|---|---|---|
| 静止 | 稳定后保持 10 s | 真值/odom 漂移、轮速、roll/pitch、接触抖动 |
| 低速直线 | 前进/后退，0.05、0.10、0.20 m/s；有空间时到 0.5–1 m | 实际速度、距离增益、横向漂移、朝向漂移 |
| 转向 | 顺/逆时针，0.10、0.20、0.40 rad/s；90°、180°，空间允许时 360° | 角速度增益、累积角误差、旋转中心平移、过冲 |
| 启停 | 有限时间阶跃及受控斜坡，最终零速 | 上升/稳定时间、加减速度、制动距离、残余速度 |
| 超时停车 | 停止发新指令，保留监控器 | watchdog 触发时间、实际速度归零时间、停车距离 |
| 弧线/组合 | 低速 vx+wz，之后矩形闭环 | 平移/旋转耦合、终点闭环误差 |
| 导航回归 | 多起始朝向、目标在身后、转角和狭窄通道 | 成功率、终点误差、碰撞、耗时、恢复次数 |
| 新障碍 | 仅在真实仿真传感器或独立动态感知接通后 | 是否观测、costmap 更新、避障与恢复 |

不要只用“按 odom 判断到 1 m 就结束”的实验来证明 odom 准确；至少包含固定仿真时长的激励或独立真值终止的测试。积分目标位移/转角时使用真实下发 `/cmd_vel`，区分加速段、稳态段和停车段。

横移不是当前导航基线。若任务确实要求测试麦轮 vy，可在单独仿真实验配置中给 limiter 启用保守非零 `max_linear_y` 并测试 ±vy；导航使用横移还需选用支持该行为的导航控制器及一致的 smoother 配置。不能只改一个 y 限幅就宣称全向导航已支持，也不要擅自把现有 RPP 全部替换。

正式比较 baseline 与候选时，对同一组条件至少各重复 3 次；最佳配置再跑未参与搜索的速度/路径。用于拟合和用于验收的数据分开记录。记录随机种子、初始位姿、机械臂姿态、地图/world hash 和真实 RTF；相同种子也不保证物理仿真完全确定。

#### 8.3 指标与默认验收目标

记录并输出：

- 命令跟踪：稳态 `v_true-v_cmd`、`w_true-w_cmd`，区分实际下发命令和上游期望。
- 里程计：对齐后的平移 RMSE/末端误差、heading RMSE/累积转角误差、长距离漂移。
- 导航定位：map 下估计与真值的误差、转向时滞；不要将 AMCL 修正后的位姿当底盘原始 odom。
- 瞬态：过冲、制动时间/距离、停止后的漂移和抖动。
- 系统：仿真时间/墙钟耗时、RTF、topic 频率、延迟、丢失/无效样本比例、TF 错误、控制周期超时。
- 导航：action 成功率、终点位置/朝向误差、碰撞事件/最近距离、恢复与重试次数、任务时间。

若我未给验收标准，可采用以下**初始工程目标**，并在看到基线后明确保留或合理修订；这些不是已达成结果或官方规则：

- 零障碍碰撞、无持续物理抖动/侧翻、关键数据无中断。
- 有空间的 1 m 低速直线，odom 相对真值的末端平移误差 ≤5 cm；直行 heading 漂移与横向漂移单独报告。
- 90° 转向，odom 相对真值的角度误差 ≤5°；稳态线/角速度跟踪相对误差尽量 ≤10%，接近零时改用绝对误差避免除零。
- 在持续推进的 sim clock 下，0.5 s 命令超时应按控制/看门狗周期进入零命令；实测实际停车时延和残余位移，不把“发出零命令”当作物理瞬间停车。
- 导航成功时同时满足合理的真值误差与现有 goal tolerance，多起点/多朝向重复通过；不能放宽 tolerance 或提高超时来掩盖底层错误。

碰撞必须有明确观测依据（contact 数据、几何检查、可核验的视频等）；没有 contact 传感器时说明测量方法和盲区。“日志没报错”不等于零碰撞。Gazebo 时钟可能慢于墙钟，比赛耗时两者都记录，不能用较快的模拟时间结论冒充墙钟 8 分钟达标。

#### 8.4 参数搜索顺序

1. 先消除实现/接线/时钟/配置未生效问题，再校准参数。查证 X/Y multiplier 的源码不一致、0.094 与 0.10 半径差异、实际渲染/传感器状态。
2. 保持模型和接触不变，先做小范围运动学搜索；优先半径有效增益与统一轮距乘数。以当前值为中心，例如 ±5%～10% 的局部网格，先列出候选、约束及判据。不要声称这个范围一定足够。
3. 如果误差随速度、方向、负载明显变化，检查接触摩擦、轮子滑移、质量/惯量、关节动力学、物理步长。修正物理模型后重建运动学基线；不把两类变化混进一个无法解释的候选。
4. 底盘稳定后，协调底层限制、limiter 与 smoother 的速度、加速度和 timeout，专门分析 0.1 rad/s 导航角速度限制是否是旋转缓慢的主因。
5. 再调 odom 发布/TF 外推、scan 频率、AMCL 门限/噪声。提高频率前查看 RTF 和消息时延；不要单纯增大 transform tolerance 来掩盖滞后。
6. 最后调 RPP、规划、costmap footprint/inflation、goal/progress checker，并回归不同朝向和路径。

每轮先陈述可检验的假设，只改一组有明确耦合关系的参数。把安全条件作为硬约束，然后比较物理可信度、误差、稳定性和耗时。若使用加权目标函数，列明单位、归一化尺度和权重，不能让速度提升抵消碰撞。

维护 `baseline`、`candidate`、`best`：失败/退化候选回退至 best，保存原始数据与原因。连续若干轮无可重复改进时，停止盲搜并给出原因或转入新的有证据的假设。允许最终证明现有配置更好，不要为制造“改动”保留退化参数。

### 9. 当前整场启动的已知限制

底盘实验结束后才考虑完整 bringup 回归。当前 `competition.launch.py` 默认 `start_simulation=true`、`start_nav2=true`、`dry_run=false`，任务配置又为 `auto_start=true`；因此它可能主动发起导航，不是单纯打开仿真窗口。

同时存在以下已知不一致，必须与底盘参数问题分开：

- `competition_manager.py` 当前请求 `living_room_scan`，但 `regions.yaml` 中是 `living_room_scantable_1`～`living_room_scantable_4`；没有对应的 `living_room_scan`。这会阻止该流程正常进行，不应靠调控制器解决。
- 四个客厅扫描位和 `dining_table_approach` 当前 `verified=false`，默认命名导航 client 拒绝它们。应依据地图、footprint 和实际仿真验证后再标记；不要批量设 true 绕过验证。
- `start` 区域为 map `(0,0,0)`，不是当前 spawn 对应的 `(-3,1.5,0)`，不要将它误当 AMCL 初始位姿。
- task manager 当前 `deadline_seconds=480`、导航最大尝试默认 8 次、重试延迟 4 s，扫描/报告阶段仍有定时推进逻辑。`DONE` 本身不能证明视觉计数或真实抓取成功。
- 比赛层 targets 锁定不等于所有下游服务都有同等锁定；当前 mock 与真实流程能力边界要单独说明。

只为底盘与基础导航调参时，不必修改比赛状态机。需要验证命名区域/整场时，先核实设计意图并做最小修复，再分别报告该修复和参数优化的效果。默认不启用真实抓取阶段。

### 10. 最终交付与完成条件

至少交付：

1. 最佳配置或证明原基线应保留的结论；列出每个参数的文件、完整 YAML 路径、旧值、新值、单位、修改理由和生效验证。
2. 可复用的启动、测量、评分、清理和回归脚本，必要配置与简明使用文档。以后我只给新的目标，你能沿用同一闭环。
3. 一份中文调参报告，例如 `src/vector_rosbot_control_project/docs/tuning_report_<run_id>.md`，包含基线/候选/最佳对比表、重复试验统计、图表链接、失败实验和剩余限制。
4. 实验数据目录：manifest、源配置快照及 hash、实际参数 dump、world/map/模型版本、进程与环境记录、逐轮 metrics CSV/JSON、必要 rosbag/截图/日志。大文件保留在实验目录，报告链接它们，不提交生成目录、视频、rosbag、权重或密钥。
5. 基于本轮原始备份的可操作回滚步骤，覆盖上层与厂商改动；不能只说 `git checkout`，因为它会丢失用户原有未提交修改。
6. 构建和与改动相关的验证结果。修改控制算法时加入能验证实际行为的最小测试；保留现有 `test_velocity_limiter.py`、`test_tracking.py` 的相关回归。静态配置小改动以解析、实际加载与仿真数据验证为主，不写照抄 YAML 数值的无意义测试。
7. 对每个改动仓库做 diff 检查，明确哪些差异本来就存在；清理自己启动的测试进程并确认最后停车。若需留下已验证的 Gazebo/RViz 展示会话，必须确保没有活动运动命令/导航目标，报告保留的 job ID 和关闭方式。

只有实际启动、完成实验、核对配置生效、取得有效数据并完成回归后，才能说“自动调参完成”。GUI、动态障碍、真实视觉或抓取有任何一项未验证，单独写“未验证/受限”，不能混入已通过项目。若受外部条件阻碍，交付已完成的脚本、证据和明确阻碍，不编造测量结果。

现在请开始：先完成源码/环境/进程与有效参数审计，建立基线实验，随后自主启动并管理 Gazebo 与 RViz，执行第一组低速直行、顺逆转向和停车试验，根据实际数据持续迭代直到完成上述交付。

## Prompt 结束

---

## Harness 接入说明（供使用者参考）

仅有 prompt 不会自动安装缺失工具。当前本机文档说明，自动管理长驻仿真需要可用的 `bash` 后台能力及 jobs 控制工具；shell 本身没有持续 PTY。这些事实来自本机 [tool-bash 文档](/home/steno/deepseek-harness/packages/shell/tool-bash/README.zh.md)、[shell 文档](/home/steno/deepseek-harness/packages/shell/shell/README.zh.md) 和 [tool-jobs 文档](/home/steno/deepseek-harness/packages/jobs/tool-jobs/README.zh.md)。工具 schema 与插件是否启用应由目标会话核实。

本机 tool-bash 文档给出的组件包括 `@deepseek-ai/dsh-shell-env`、`@deepseek-ai/dsh-tool-bash`、`@deepseek-ai/dsh-jobs-local`、`@deepseek-ai/dsh-tool-jobs`，配合已选的本地或沙箱 bash 执行器。不要为本任务重复加载多个冲突的执行器，也不要直接覆盖已有 harness 配置。

在 Web UI 里明确选择完整 ROS 工作区；启动目录与选中工作区并非必然相同，见本机 [Web UI 使用说明](/home/steno/deepseek-harness/docs/user/guide/index.zh.md)。桌面/GPU/进程执行权限需由实际运行 harness 的账户和权限策略提供；保持已有策略，遇到具体拒绝再按正式机制处理。

Gazebo Fortress 的 `--headless-rendering` 使用 EGL/OGRE2，server 无 GUI 与“不需要渲染能力”并不等价，见 [Gazebo 6 无头渲染官方说明](https://gazebosim.org/api/sim/6/headless_rendering.html)。Harness 上游入口见 [DeepSeek Harness 官方仓库](https://github.com/deepseek-ai/deepseek-harness)；本 prompt 的工具细节优先依据本机版本。
