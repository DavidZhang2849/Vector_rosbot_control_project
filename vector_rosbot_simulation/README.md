# vector_rosbot_simulation

这是团队稳定入口，内部复用厂商 `rosbot_gazebo`，默认启动 ROSbot XL 的 `manipulation` 配置和 OpenMANIPULATOR-X。

```bash
ros2 launch vector_rosbot_simulation rosbot_simulation.launch.py
```

启动入口会在启动前自动回收**运行同一比赛世界**的残留 Gazebo 进程及其子进程，
避免新的控制器连接到旧的 `/controller_manager`，从而出现
`Controller already loaded`。它不会终止运行其他世界的 Gazebo 仿真；因此以后
不需要为这个问题手动执行 `pkill`。

该入口使用 ROSbot XL 的 `manipulation` 配置，其中已挂载 `LDR06`
（RPLIDAR S3）。默认启动项目自带 RViz，但不再向 Gazebo 注入容易产生
`Lidar pointer is not set` 的雷达面板。若只需运行仿真而不打开 RViz，可传入
`rviz:=false`。

可在另一个终端确认雷达是否正常：

```bash
ros2 topic hz /scan
ros2 topic echo /scan --once
```

如果 RViz 没有红色扫描点，依次确认 `Fixed Frame` 为 `base_link`、
LaserScan 的 Topic 为 `/scan`、Reliability Policy 为 `Best Effort`。

取得组委会 ROS 2 world 后，用 `gz_world:=/绝对路径/比赛世界.sdf`
替换默认示例世界。不要修改厂商 launch 来写死团队路径。
