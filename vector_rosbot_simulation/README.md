# vector_rosbot_simulation

这是团队稳定入口，内部复用厂商 `rosbot_gazebo`，默认在 WPR `example.world` 中启动 ROSbot XL 的 `manipulation` 配置和 OpenMANIPULATOR-X。

本机主工作区为 `/home/steno/husarion_rosbot_ws`，WPR 资源安装在
`/home/steno/wpr_ros2_ws`。启动文件优先通过包索引查找 WPR；未 source
WPR overlay 时，会回退到本机的上述安装位置。

构建并加载环境后即可启动：

```bash
source /opt/ros/humble/setup.bash
source ~/wpr_ros2_ws/install/setup.bash
cd ~/husarion_rosbot_ws
colcon build --symlink-install --packages-up-to vector_rosbot_bringup
source ~/husarion_rosbot_ws/install/setup.bash
ros2 launch vector_rosbot_simulation rosbot_simulation.launch.py rviz:=false
```

默认世界为
`/home/steno/wpr_ros2_ws/install/wpr_simulation_ros2/share/wpr_simulation_ros2/worlds/example.world`，
匹配的唯一基准地图是本仓库 `vector_rosbot_mapping/maps/example_map.yaml`。该地图
原点对应 WPR 世界坐标 `(-1, -2)`；机器人默认在世界坐标 `(-4, -0.5)` 生成，
因此 AMCL 的默认地图位姿为 `(-3, 1.5, 0)`。若 WPR
安装在其他位置，传入 `wpr_share:=/path/to/share/wpr_simulation_ros2`。

启动入口会在启动前自动回收**运行同一比赛世界**的残留 Gazebo 进程及其子进程，
避免新的控制器连接到旧的 `/controller_manager`，从而出现
`Controller already loaded`。它不会终止运行其他世界的 Gazebo 仿真；因此以后
不需要为这个问题手动执行 `pkill`。

该入口使用 ROSbot XL 的 `manipulation` 配置，其中已挂载 `LDR06`
实时避障另外启用 `vector_obstacle_scan` Gazebo 系统插件，以 20 Hz 从**当前场景**的碰撞包围盒生成 `/scan_obstacles`，并桥接到 ROS。它不读取保存地图、不依赖 GPU；运行中插入、移动和删除有 `collision` 的小物体都能更新扫描。Nav2 的两张代价地图默认同时使用此话题与 `/scan`。默认检测 `base_link` 上方 0.03–0.60 m，可通过 `obstacle_min_height`、`obstacle_max_height` 调整；这是覆盖底盘高度带的保守投影，并非实体二维雷达模型。

插件随本包构建，依赖 Fortress 的 `ignition-gazebo6`、`ignition-plugin` 和 `ignition-common4` 开发库。启动时生成临时 world 加载插件，退出时清理，不修改厂商世界。支持 box、capsule、sphere、cylinder、ellipsoid、polyline、plane、heightmap 和 mesh；包围盒会扩大不规则物体，只有 visual 的物体不参与检测。无法解析精确尺寸的碰撞体会使用默认 1 m 的保守立方包围盒并继续扫描，可通过 `obstacle_unknown_geometry_size` 调整，不再让远处单个模型中断整套导航。详细边界和验收步骤见[导航说明](../vector_rosbot_navigation/README.md#costmap-与避障边界)。

如果 GPU Sensors 插件在本机崩溃，可显式关闭 GPU 传感器，继续验证 CPU 避障：

```bash
ros2 launch vector_rosbot_simulation rosbot_simulation.launch.py \
  gpu_sensors:=false gz_headless_mode:=true rviz:=false
```

此时 RGB/深度相机和 GPU lidar 不工作；`/scan`、`/scan_obstacles` 与底盘仿真仍可用。默认 `gpu_sensors:=true` 保留原有相机功能。

合成 `/scan` 是 ROS 话题，不是 Gazebo 传感器；请在导航 RViz 中查看。可在
另一个终端确认频率与数据：

```bash
ros2 topic hz /scan
ros2 topic hz /scan_obstacles
ros2 topic echo /scan --once
```

如果扫描 RViz 没有红色扫描点，依次确认 `Fixed Frame` 为 `base_link`、
LaserScan 的 Topic 为 `/scan`、Reliability Policy 为 `Best Effort`。

取得组委会 ROS 2 world 后，必须同时传入匹配的世界和地图：

```bash
ros2 launch vector_rosbot_simulation rosbot_simulation.launch.py \
  gz_world:=/绝对路径/比赛世界.sdf \
  map_file:=/绝对路径/比赛地图.yaml
```

不要修改厂商 launch 来写死团队路径。

## 自动回归

构建后运行以下测试，需允许 Gazebo 本机进程间通信：

```bash
colcon test --packages-select vector_rosbot_simulation vector_rosbot_navigation
colcon test-result --verbose
```

`test_obstacle_scan` 在无 GUI/GPU 的 Gazebo Server 中先发布空场扫描，再插入此前会造成断流的 capsule 碰撞体、改变其位置、删除它，校验回波和清除，并确认机器人自身碰撞体被排除；它还插入无法读取的 mesh，验证扫描仍持续并使用 1 m 保守占位。几何测试覆盖低物体、检测高度/量程和旋转包围盒。导航包另测扫描缺失、过期、未来时间戳和仿真时钟重置。完整运动验收见导航说明中的步骤。
