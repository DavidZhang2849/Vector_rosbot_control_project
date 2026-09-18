# vector_rosbot_bringup

三个入口：

- `demo.launch.py`：不启动 Gazebo、不移动机器人，以假检测和 dry-run 状态机验证接口。
- `competition.launch.py`：组合仿真、底盘、导航、视觉、机械臂、状态机和诊断。
- `waypoint_inspection.launch.py`：手动比赛链第一步；必须给出 `gz_world`，默认启动
  真值里程计、Nav2 和持续视觉。完整四步命令及可选参数见仓库根目录 README。

安全起步：

```bash
ros2 launch vector_rosbot_bringup competition.launch.py \
  start_nav2:=false dry_run:=true \
  use_mock_perception:=true use_mock_manipulation:=true
```

逐项打开功能，不要一次把所有 mock 都替换掉。正式比赛配置至少需要：

- `gz_world` 指向组委会 world；
- `map` 指向赛前地图；
- Nav2 使用团队验证过的完整 params；
- regions 全部 verified；
- 真实 detector 输出 map-frame 目标；
- 真实 PickPlace server 通过仿真回归；
- `dry_run:=false`，并由允许的 start 机制触发。
