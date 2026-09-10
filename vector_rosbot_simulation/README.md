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

该入口使用 ROSbot XL 的 `manipulation` 配置，其中已挂载 `LDR06`
（RPLIDAR S3）。由于本机 RTX 50xx 的 Gazebo `gpu_lidar` 无有效回波，入口
将原始仿真流隔离到 `/scan_gazebo`，并启动 `map_lidar` 在匹配地图上生成唯一、
确定性的 `/scan`。默认扫描频率为 30 Hz，可用 `lidar_rate:=频率` 调整；
`odom → base_link` TF 默认以 50 Hz 短时外推，可用 `odom_tf_rate:=频率` 调整。扫描消息
保留 Gazebo 位姿的采样时间，以便 AMCL 在转向时与同一时刻的里程计配对。
Gazebo 默认启动图形界面，RViz 默认不启动；导航 RViz 可由
`navigation.launch.py` 或比赛入口的 `rviz:=true` 打开。无桌面环境运行时传入
`gz_headless_mode:=true`。

合成 `/scan` 是 ROS 话题，不是 Gazebo 传感器；请在导航 RViz 中查看。可在
另一个终端确认频率与数据：

```bash
ros2 topic hz /scan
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
