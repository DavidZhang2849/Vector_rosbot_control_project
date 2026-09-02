# vector_rosbot_simulation

这是团队稳定入口，内部复用厂商 `rosbot_gazebo`，默认启动 ROSbot XL 的 `manipulation` 配置和 OpenMANIPULATOR-X。

```bash
ros2 launch vector_rosbot_simulation rosbot_simulation.launch.py
```

取得组委会 ROS 2 world 后，用 `gz_world:=...` 替换默认示例世界。不要修改厂商 launch 来写死团队路径。

