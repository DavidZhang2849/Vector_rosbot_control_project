# vector_rosbot_navigation

本包提供 ROS 2 Humble 的基础导航：在 RViz 中设置初始位姿和目标点，AMCL 在已保存的地图中定位，Nav2 规划路径、跟踪路径并通过 costmap 避障。启动后等待手动目标，不会自动前往示例坐标。

ROS1 `move_base` 的功能在 Nav2 中由多个节点协作完成：

| 功能 | 本包启用的 Nav2 组件 |
|---|---|
| 接收目标、调度规划/控制/恢复 | `bt_navigator`，提供 `/navigate_to_pose` action |
| 全局路径规划 | `planner_server` + NavFn |
| 局部轨迹和速度控制 | `controller_server` + Regulated Pure Pursuit (RPP) |
| 地图定位 | `map_server` + `amcl`，发布 `map → odom` |
| 障碍表示和安全距离 | 全局与局部 `costmap` 的 static、obstacle、inflation 三层 |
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

终端二：启动导航（默认读取 `vector_rosbot_mapping/maps/example_map.yaml` 和同目录的 PGM）：

```bash
ros2 launch vector_rosbot_navigation navigation.launch.py
```

1. 确认 Gazebo 正在运行、地图显示在 RViz 中，`Fixed Frame` 为 `map`。
2. 点击 **2D Pose Estimate**，在地图上机器人实际位置按住左键拖动，指定朝向。AMCL 收到 `/initialpose` 后才建立 `map → odom`；确认激光点与地图墙面基本重合。
3. 等待 **Navigation 2** 面板显示导航就绪。点击 **Nav2 Goal**，在空闲区域按住左键拖动，指定目标位置与最终朝向。
4. 观察全局路径/局部碰撞预测弧线、costmap 和机器人足迹；机器人将导航过去。需要中止时使用 **Navigation 2** 面板的取消按钮。

`example_map.yaml` 必须与当前世界匹配；换世界后先建图保存，再传入对应地图：

```bash
ros2 launch vector_rosbot_navigation navigation.launch.py \
  map:=/absolute/path/to/my_map.yaml
```

使用实机时先启动厂商底盘、传感器与 EKF，再添加 `use_sim_time:=false`。AMCL 导航期间应停止 SLAM Toolbox，避免两个节点同时发布 `map → odom`。

## 参数与接口

| Launch 参数 | 默认值 | 用途 |
|---|---|---|
| `start_nav2` | `true` | 启动定位、导航、限速和可选 RViz |
| `map` | mapping 包的 `maps/example_map.yaml` | 当前世界的占据栅格地图 |
| `params_file` | 本包 `config/nav2_params.yaml` | 完整的 Humble Nav2 参数 |
| `use_sim_time` | `true` | 仿真时使用 `/clock`，实机设 `false` |
| `odom_topic` | `/odometry/filtered` | 厂商 EKF 的实际输出；自定义底盘可改为 `/odom` |
| `rviz` | `true` | 打开带导航面板的 RViz |
| `rviz_config` | 本包 `rviz/navigation.rviz` | RViz 配置路径 |
| `start_velocity_limiter` | `true` | 已由其他入口启动限速节点时设 `false` |
| `start_named_client` | `true` | 保留原有房间名导航接口，可独立关闭 |

要求机器人提供 `/scan`（LaserScan）、`/odometry/filtered`（Odometry）和 `odom → base_link → 激光坐标系` 的 TF。`/robot_description` 用于 RViz 模型显示。AMCL 使用 `base_link` 和麦克纳姆底盘对应的 `OmniMotionModel`；基础导航只使用前进/转向，匹配现有限速器的横向速度上限 0。

速度链路为：

```text
controller_server / behavior_server
  → /cmd_vel_nav → velocity_smoother
  → /vector/cmd_vel_raw → velocity_limiter → /cmd_vel → 底盘
```

导航速度上限为 0.20 m/s、0.60 rad/s，速度输入超时为 0.5 s。不要在导航时同时运行 teleop。`competition.launch.py` 已关闭导航包内的重复限速器和 RViz，继续使用比赛入口已有的限速节点。

## Costmap 与避障边界

`config/nav2_params.yaml` 启用了全局与局部地图的静态地图层、`/scan` 障碍标记/射线清除层和 0.55 m 膨胀层。全局规划不穿越未知区域；RPP 根据曲率和障碍距离减速，并沿预测运动轨迹检查碰撞。局部地图为 3 m × 3 m 的滚动窗口，激光超过 0.5 s 未更新时障碍层会变为未就绪状态。

初始足迹采用 0.35 m 外包圆，另加 0.02 m padding，让 NavFn 规划与局部碰撞检查在各个朝向使用一致的安全范围。要求机械臂和载荷收拢在此范围内；伸出时，必须同步扩大两个 costmap 的 `robot_radius`（或改为实测 `footprint` 并验证规划器的足迹适配）。这是基础二维激光避障，低于或高于扫描平面的障碍物仍可能漏检；膨胀层不能保证任意场景下零碰撞。

## 检查与复现

完成初始位姿设置后，应能看到各生命周期节点为 `active`，并出现定位、地图和导航 action：

```bash
ros2 lifecycle get /amcl
ros2 lifecycle get /planner_server
ros2 lifecycle get /controller_server
ros2 lifecycle get /bt_navigator
ros2 action list -t
ros2 topic hz /scan
ros2 topic hz /odometry/filtered
ros2 run tf2_ros tf2_echo map base_link
ros2 topic info /cmd_vel --verbose
```

`/cmd_vel` 的导航发布者应只有 `velocity_limiter`；如果机器人不动，先检查初始位姿、扫描、里程计、TF 和生命周期状态。地图文件不存在时 launch 会直接给出错误。

最小验收：先在开阔处选取近距离目标并确认到达；再在路径中放置激光能看到的障碍，确认 costmap 出现障碍及膨胀区、机器人绕行或停下；最后验证取消目标能停止运动。可在测试前录制以下话题，输出保存在工作区外，不提交 rosbag：

```bash
ros2 bag record -o /tmp/vector_nav_check \
  /clock /tf /tf_static /scan /odometry/filtered /map /amcl_pose \
  /plan /lookahead_arc /local_costmap/costmap /global_costmap/costmap \
  /cmd_vel_nav /vector/cmd_vel_raw /cmd_vel /initialpose \
  /navigate_to_pose/_action/status
```

## 房间名导航兼容入口

地图由 `map_server` 读取 `example_map.yaml`；`named_navigation_client` 另行读取 `config/regions.yaml`，把房间名转换成 `NavigateToPose` goal。RViz 点选目标不需要修改 regions。房间名接口仍拒绝 `verified: false` 的示例区域；实测后才将对应项标成 `verified: true`。

```bash
ros2 topic pub --once /vector/navigation/request_region std_msgs/msg/String \
  "{data: living_room_scan}"
```

仅运行原有客户端时使用 `start_nav2:=false`。该模式不会启动 AMCL、Nav2、RViz 或限速器。
