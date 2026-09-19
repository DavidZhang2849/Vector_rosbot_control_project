# vector_rosbot_navigation

本包提供 ROS 2 Humble 的基础导航：AMCL 在已保存的地图中定位，Nav2 规划并跟踪路径，局部 costmap 使用雷达数据避障。默认 Gazebo 出生点映射到 AMCL 位姿 `(-3, 1.5, 0)`；也可在 RViz 中重新设置初始位姿和目标点。

ROS1 `move_base` 的功能在 Nav2 中由多个节点协作完成：

| 功能 | 本包启用的 Nav2 组件 |
|---|---|
| 接收目标、调度规划/控制/恢复 | `bt_navigator`，提供 `/navigate_to_pose` action |
| 全局路径规划 | `planner_server` + NavFn |
| 局部轨迹和速度控制 | `controller_server` + DWB (`dwb_core::DWBLocalPlanner`) |
| 地图定位 | `map_server` + `amcl`，发布 `map → odom` |
| 障碍表示和安全距离 | 全局和局部 `costmap` 均使用 static + obstacle + inflation |
| 恢复与速度处理 | `behavior_server`、`velocity_smoother`、团队 `velocity_limiter` |

参考：[Nav2 Humble BT Navigator](https://github.com/ros-navigation/navigation2/blob/humble/nav2_bt_navigator/README.md)、[Humble bringup](https://github.com/ros-navigation/navigation2/blob/humble/nav2_bringup/launch/bringup_launch.py)。

## 启动与 RViz 操作

在工作区构建并加载环境，每个新终端都需要 `source install/setup.bash`：

```bash
cd ~/husarion_rosbot_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to vector_rosbot_bringup
source install/setup.bash
```

终端一：启动当前仓库使用的 ROSbot XL 仿真，由导航包打开 RViz：

```bash
ros2 launch vector_rosbot_simulation rosbot_simulation.launch.py rviz:=false
```

终端二：启动导航（默认读取唯一基准地图 `vector_rosbot_mapping/maps/example_map.yaml` 和同目录的 PGM）：

```bash
ros2 launch vector_rosbot_navigation navigation.launch.py
```

1. 确认 Gazebo 正在运行、地图显示在 RViz 中，`Fixed Frame` 为 `map`。
2. 默认出生点无需手动初始化；若改变了生成位姿，点击 **2D Pose Estimate**，在实际位置拖动指定朝向。确认激光点与地图墙面基本重合。
3. 等待 **Navigation 2** 面板显示导航就绪。点击 **Nav2 Goal**，在空闲区域按住左键拖动，指定目标位置与最终朝向。
4. 观察全局路径/DWB 局部轨迹、costmap 和机器人足迹；机器人将导航过去。需要中止时使用 **Navigation 2** 面板的取消按钮。

`example_map.yaml` 必须与当前世界匹配；换世界后先建图保存，再传入对应地图：

```bash
ros2 launch vector_rosbot_navigation navigation.launch.py \
  map:=/absolute/path/to/my_map.yaml
```

使用实机时先启动厂商底盘、传感器与 EKF，再添加 `use_sim_time:=false odom_topic:=/odometry/filtered`。AMCL 导航期间应停止 SLAM Toolbox，避免两个节点同时发布 `map → odom`。

## 参数与接口

| Launch 参数 | 默认值 | 用途 |
|---|---|---|
| `start_nav2` | `true` | 启动定位、导航、限速和可选 RViz |
| `map` | mapping 包的 `maps/example_map.yaml` | 当前 WPR 世界的唯一基准占据栅格地图 |
| `params_file` | 本包 `config/nav2_params.yaml` | 完整的 Humble Nav2 参数 |
| `use_sim_time` | `true` | 仿真时使用 `/clock`，实机设 `false` |
| `use_sim_obstacles` | 跟随 `use_sim_time` | 仿真同时要求 `/scan_obstacles`；实机默认关闭此仿真数据源 |
| `odom_topic` | `/odometry/wheels` | 本机仿真的有效轮速里程计；实机改为 `/odometry/filtered` |
| `amcl_update_min_a` | `0.005` | AMCL 执行一次扫描更新所需的最小转角（rad） |
| `amcl_update_min_d` | `0.005` | AMCL 执行一次扫描更新所需的最小位移（m） |
| `rviz` | `true` | 打开带导航面板的 RViz |
| `rviz_config` | 本包 `rviz/navigation.rviz` | RViz 配置路径 |
| `start_velocity_limiter` | `true` | 已由其他入口启动限速节点时设 `false` |
| `start_named_client` | `true` | 保留原有房间名导航接口，可独立关闭 |
| `start_waypoint_sequence` | `false` | 显式启用全部巡检航点的自动顺序导航 |

仿真要求提供 `/scan`（LaserScan）、`/odometry/wheels`（Odometry）和 `odom → base_link → 激光坐标系` 的 TF。`wheel_odometry_tf` 从轮速里程计发布仿真所需 TF，并隔离全零 IMU 导致的无效厂商 EKF TF。`/robot_description` 用于 RViz 模型显示。AMCL 使用 `base_link` 和麦克纳姆底盘对应的 `OmniMotionModel`；基础导航只使用前进/转向，匹配现有限速器的横向速度上限 0。

AMCL 没有独立的“定位发布频率”参数：每收到一帧新扫描，并且位移超过
`update_min_d` 或转角超过 `update_min_a` 时才执行滤波更新。本配置配合 60 Hz
合成雷达将两个阈值设为 `0.005`，使慢速转向也能逐帧修正；扫描使用 Gazebo
采样时间戳，避免旧扫描和新里程计造成 yaw 偏差。修改这些参数后需要重启导航。

速度链路为：

```text
controller_server / behavior_server
  → /cmd_vel_nav → velocity_smoother
  → /vector/cmd_vel_smoothed → scan_watchdog
  → /vector/cmd_vel_raw → velocity_limiter → /cmd_vel → 底盘
```

导航速度上限为 0.15 m/s、0.50 rad/s；平滑器输入超时为 0.3 s，底盘限速器输入超时为 0.5 s。不要在导航时同时运行 teleop。`competition.launch.py` 已关闭导航包内的重复限速器和 RViz，继续使用比赛入口已有的限速节点。

## Costmap 与避障边界

`config/nav2_params.yaml` 使用 `RotationShimController` 包装 DWB。当新路径的初始方向与
车头方向相差至少 0.785 rad（45°）时，控制器先执行带碰撞预测的原地转向；角差降至
0.35 rad 后再交给 DWB。DWB 每秒评估 20 次候选速度及未来 2.5 s 的轨迹。
`BaseObstacle` 对整条轨迹检查致命/内切膨胀障碍；路径评分允许绕开原路径附近的临时
障碍。全局地图也接收实时障碍，NavFn 可随行为树的周期规划更新绕行路径；没有可行
轨迹时控制失败并停车/进入恢复。

| 默认参数 | 数值 | 用途 |
|---|---|---|
| 前进 / 转向上限 | 0.15 m/s / 0.50 rad/s | 降低接近障碍时的行驶速度；DWB 不倒车、不横移 |
| 前进加速 / 制动 | 0.10 / 0.30 m/s² | DWB 与平滑器一致；理想情况下 0.15 m/s 制动需 0.5 s、约 3.75 cm，另需计入传感器和执行延迟 |
| 局部地图 | 4 × 4 m，2.5 cm 栅格，10 Hz 更新 | 表示小物体并及时更新其位置 |
| 全局地图 | 5 cm 栅格，5 Hz 更新 | 临时障碍参与全局重规划 |
| 足迹 / padding | 0.40 m 外包圆 / 0.05 m | 两张地图一致；机械臂、载荷须收拢在此范围内 |
| 膨胀半径 / 衰减系数 | 0.55 m / 3.0 | 让候选轨迹倾向保持较大间距；膨胀外圈属于软代价 |
| 前方路径评分范围 | 0.8 m | 先跟随附近绕行段，避免远端目标评分阻止必要的绕行 |
| 轨迹采样 | 20 × 1 × 40 个速度，0.1 s 时间步长 | 最高速度下相邻预测点间距 1.5 cm |
| 障碍标记 / 清除范围 | 3.0 / 3.5 m | 检测新物体，清除已移走物体的可见旧位置 |
| 扫描最大间隔 | 0.2 s | 任一启用的数据源超时即令障碍层不就绪；此参数单位为秒 |

仿真默认使用两种扫描：`/scan` 来自保存地图，供 AMCL 定位和静态障碍观测；`/scan_obstacles` 来自 Gazebo 中的 CPU 碰撞几何扫描，专门处理实时场景变化。后者不依赖 GPU，以 20 Hz、720 条射线投影 `base_link` 上方 0.03–0.60 m 高度带内的碰撞包围盒，因此可以看到低于实体雷达扫描平面的小箱子。新增、移动、删除物体都会更新扫描；`scan_watchdog` 在平滑器之后检查所有必需扫描的采样时间，数据缺失、无有效射线或超过 0.2 s 未更新时输出零速度；DWB 和恢复动作共用此门控。数据恢复后才允许后续指令通过。

这是仿真中的理想化传感器：包围盒会保守放大旋转物体、圆柱和复杂网格，无法表示网格内部空洞；它不是实机雷达的精度模型。障碍必须有 SDF `collision`，只有 `visual` 的模型不能用于验收。默认支持 box、capsule、sphere、cylinder、ellipsoid、polyline、plane、heightmap 和 mesh。无法读取精确边界时会记录模型名称、实体编号和几何类型，使用默认 1 m 的保守立方体继续发布；这可能产生额外绕行，但不会因远处单个模型造成扫描断流和异常停车。检测高度外、射线之间过细、突然出现在制动距离内的物体仍无法保证避让。实机使用 `use_sim_time:=false` 后只订阅真实 `/scan`，低矮障碍需另接深度/点云传感器。

这些参数优先留出余量，可能拒绝狭窄通道。扩展机械臂或更换载荷后先测量完整足迹，再同步调整两张 costmap；不要只缩小 padding 来强行通过门口。参数说明参考 [Humble DWB](https://github.com/ros-navigation/navigation2/tree/humble/nav2_dwb_controller) 和 [Humble ObstacleLayer](https://api.nav2.org/nav2-humble/html/obstacle__layer_8cpp_source.html)。

## 检查与复现

完成初始位姿设置后，应能看到各生命周期节点为 `active`，并出现定位、地图和导航 action：

```bash
ros2 lifecycle get /amcl
ros2 lifecycle get /planner_server
ros2 lifecycle get /controller_server
ros2 lifecycle get /bt_navigator
ros2 action list -t
ros2 topic hz /scan
ros2 topic hz /scan_obstacles  # 仿真默认必须存在
ros2 topic hz /odometry/wheels
ros2 run tf2_ros tf2_echo map base_link
ros2 topic info /cmd_vel --verbose
```

`/cmd_vel` 的导航发布者应只有 `velocity_limiter`；如果机器人不动，先检查初始位姿、扫描、里程计、TF 和生命周期状态。地图文件不存在时 launch 会直接给出错误。

最小验收（Gazebo）：

1. 在开阔区域选择目标，确认 DWB 能前进、转弯和完成最终朝向；另测机器人背后的目标。
2. 行驶中在前方至少 1 m 处新增带 collision 的小箱子（例如 10 × 10 × 10 cm），再加入第二个；确认 `/scan_obstacles` 出现回波、两张 costmap 标记及膨胀，机器人绕行或停车，无接触。
3. 移动物体，确认旧位置在重新可见后清除；删除物体，确认通道恢复并能重新导航。完全堵住通道时应停车或有限恢复，不能穿过障碍。
4. 导航期间停止 `gz_obstacle_scan_bridge`，确认扫描门控超时后 `/cmd_vel` 归零（最多另加一个 50 ms 检查周期及通信/执行延迟）；恢复扫描后重新发送目标。再测试取消目标和窄门。

本机 GPU 渲染崩溃时，仿真启动加 `gpu_sensors:=false`，保留 CPU 避障扫描和定位扫描（相机将关闭）。可在测试前录制以下话题，输出保存在工作区外，不提交 rosbag：

```bash
ros2 bag record -o /tmp/vector_nav_check \
  /clock /tf /tf_static /scan /scan_obstacles /odometry/wheels /map /amcl_pose \
  /plan /local_plan /local_costmap/costmap /global_costmap/costmap \
  /cmd_vel_nav /vector/cmd_vel_smoothed /vector/cmd_vel_raw /cmd_vel /initialpose \
  /navigate_to_pose/_action/status
```

## 房间名导航兼容入口

地图由 `map_server` 读取 `example_map.yaml`；`named_navigation_client` 另行读取 `config/regions.yaml`，把房间名转换成 `NavigateToPose` goal。RViz 点选目标不需要修改 regions。房间名接口拒绝 `verified: false` 的区域。

该入口同样带失败重试：目标失败或被 Nav2 拒绝时，先执行一次
`/spin` 清障（`recovery_spin_enabled`、`recovery_spin_yaw`、
`recovery_spin_timeout`），再提交新目标触发重新规划，最多
`recovery_max_retries` 次；期间依次发布 `recovering:<房间名>`、`started:<房间名>`
和最终结果。取消服务 `/vector/navigation/cancel` 优先于恢复：被取消的导航不会
再触发旋转或重试。

```bash
ros2 topic pub --once /vector/navigation/request_region std_msgs/msg/String \
  "{data: living_room_scan}"
```

仅运行原有客户端时使用 `start_nav2:=false`。该模式不会启动 AMCL、Nav2、RViz 或限速器。

## 九点顺序导航

`sequential_waypoint_navigator` 直接以 `vector_rosbot_mapping/config/regions.yaml`
为准：按文件顺序逐个向 Nav2 的 `/navigate_to_pose` action 发送所有
`verified: true` 且 `navigate != false` 的区域（`start` 是 `(0,0,0)` 起点标记，
`navigate: false`，不参与巡检）。`config/navigation.yaml` 的 `route` 留空即导航
全部区域；填显式列表则只跑该子集。当前
`manage_camera` 默认为 `false`，因此目标成功后按 `wait_seconds` 等待；当前配置为
2.0 秒，随后发送下一个目标，不执行其他到点操作。

同一位置的多朝向用 `extra_orientations` 表示（见
`vector_rosbot_mapping/README.md`）。到达并停留 `wait_seconds` 后，节点用同一个
Nav2 `/spin` 服务器原地转到每个额外朝向：先用 TF 的 `map → base_link` 求当前 yaw，
再以增量转到该绝对朝向，因此不会依赖“同位置再发一个 NavigateToPose”。每个朝向同样
停留 `wait_seconds`，期间发布 `sweeping:<航点名>:heading <n>/<m>`，且每个朝向各发
一次 `observation_complete:<航点名>`；全部结束后才发下一个目标。单个旋转的超时由
`sweep_spin_timeout` 控制。

导航失败时不会立即结束巡检：先调用 Nav2 `behavior_server` 的 `/spin`
（`recovery_spin_action`）原地旋转清障，成功后把**同一个**航点作为新目标重新提交，
强制全局重新规划。旋转方向逐次交替（+yaw / −yaw），次数由
`recovery_max_retries` 限制（默认 `1`，即每个航点只做一次旋转清障）。

若清障后重新提交的目标**仍然**失败（或清障旋转本身失败），该航点会被**跳过**，
序列继续规划下一个航点，并以同样的方式继续往后，直到某个航点能成功规划并到达；
`skip_unreachable_waypoints:=false` 可恢复“失败即停在 `error`”的旧行为。跳过的
航点只发布 `skipped:<航点名>`，**不会**发布 `observation_complete:<航点名>`——
它从未被到达和观察，评分节点不应在未访问的位姿冻结快照。

被跳过的航点会记录在日志和终态里：如果路线走完但跳过了若干航点，仍发布
`complete`（首个字段不变，`answer_trigger` 据此释放答案），并额外用 warning 列出
被跳过的航点；如果**所有**航点都无法到达，则发布 `error`，不会谎报完成。注意若
评分冻结航点（默认 `living_room_scantable_4.2`）本身被跳过，`score_objects` 会按
既有逻辑报“导航已结束但没有收到观察结束状态”并以退出码 4 结束。

只有 `STATUS_ABORTED` 等真实失败才触发恢复，被取消的目标直接报错，避免恢复动作对抗
取消指令。启动阶段 Nav2 尚未 `active` 而拒绝目标是另一类重试，由
`maximum_goal_retries` 单独计数，不会消耗旋转预算；`/spin` 服务器完全不可用属于
恢复链路故障而非航点不可达，仍然直接报 `error`，不会把整条路线逐个跳过。

每个航点的等待结束时会在 `/vector/navigation/sequence_status` 发布
`observation_complete:<航点名>`。自动评分默认使用
`observation_complete:living_room_scantable_4.2` 冻结物品坐标；这是当前九点路线
中的第八个巡检航点。

为防止普通导航启动时机器人意外运动，此功能默认关闭。确认仿真和定位已经就绪后
显式启动：

```bash
ros2 launch vector_rosbot_navigation navigation.launch.py \
  start_waypoint_sequence:=true start_named_client:=false
```

查看顺序导航状态：

```bash
ros2 topic echo /vector/navigation/sequence_status
```

状态依次为 `ready`、`started`、`arrived`，失败重试期间还会出现
`recovering:<航点名>:rotation <n>/<上限>` 和 `retrying:<航点名>`，航点被放弃时出现
`skipped:<航点名>`，走完全部航点后为 `complete`（跳过若干航点时同样为 `complete`），
所有航点都无法到达时为 `error`。仅当显式设置 `manage_camera:=true` 时，到点期间
才会发布 `camera_on` 和 `camera_off`。完整仿真、视觉和导航可用
统一入口启动：

```bash
export VECTOR_YOLO_MODEL=/absolute/path/to/best.pt
ros2 launch vector_rosbot_bringup waypoint_inspection.launch.py \
  gz_world:=/absolute/path/to/world.sdf
```
