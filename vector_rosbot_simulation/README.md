# vector_rosbot_simulation

这是团队稳定入口，内部复用厂商 `rosbot_gazebo`，默认在 WPR `example.world` 中启动 ROSbot XL 的 `manipulation` 配置和 OpenMANIPULATOR-X。

加载 ROS 2 和当前工作空间环境后即可启动，无需运行 `run.sh`：

```bash
source /opt/ros/humble/setup.bash
source ~/husarion_rosbot_ws/install/setup.bash
ros2 launch vector_rosbot_simulation rosbot_simulation.launch.py
```

也可在加载上述环境后直接运行 Python 文件（使用默认配置）：

```bash
python3 ~/husarion_rosbot_ws/src/Vector_rosbot_control_project-SLAM/vector_rosbot_simulation/launch/rosbot_simulation.launch.py
```

默认世界的明确路径为：

```text
~/wpr_ros2_ws/install/wpr_simulation_ros2/share/wpr_simulation_ros2/worlds/example.world
```

启动文件会将同一包下的 `models` 目录加入 `IGN_GAZEBO_RESOURCE_PATH`
和 `GZ_SIM_RESOURCE_PATH`，保留已有搜索路径，因此无需手动导出变量或单独
加载 WPR 工作空间环境。该路径通过 `FindPackageShare("wpr_simulation_ros2")`
解析，只依赖 `AMENT_PREFIX_PATH`，已去掉写死的用户路径；请确保先
`source ~/wpr_ros2_ws/install/setup.bash`。需要覆盖启动参数时使用 `ros2 launch`。

该入口使用 ROSbot XL 的 `manipulation` 配置，其中已挂载 `LDR06`
（RPLIDAR S3）。RViz 默认订阅 `/scan` 并以红色点显示 360° 扫描结果；
不需要 RViz 时可传入 `rviz:=false`。

Gazebo 会在右侧加载 `Laser scan` 面板。由于 ROSbot 是启动后动态生成的，
Gazebo Fortress 的该面板不会自动刷新传感器列表：机器人出现后，在面板中
点击圆形刷新按钮，选择 `/scan`，保持 `Display Lidar Visual` 勾选即可显示
命中点；勾选 `Show Non-Hitting Rays` 可以同时显示未命中的量程射线。

可在另一个终端确认雷达是否正常：

```bash
ros2 topic hz /scan
ros2 topic echo /scan --once
```

如果 RViz 没有红色扫描点，依次确认 `Fixed Frame` 为 `base_link`、
LaserScan 的 Topic 为 `/scan`、Reliability Policy 为 `Best Effort`。

取得组委会 ROS 2 world 后，用 `gz_world:=/绝对路径/比赛世界.sdf`
替换默认示例世界。不要修改厂商 launch 来写死团队路径。
