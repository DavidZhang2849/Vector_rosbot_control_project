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

每一步都必须检查规划/执行结果、超时和取消。视觉目标要先从相机或 `map` 转换至 MoveIt planning frame；桌面、底盘和相机架要加入 planning scene。

手动启用轨迹示例前，必须先在仿真中确认 action 名和四个 joint 名：

```bash
ros2 run vector_rosbot_manipulation joint_trajectory_demo \
  --ros-args -p enabled:=true
```

不要在真实机器人附近有人或障碍物时运行示例。

