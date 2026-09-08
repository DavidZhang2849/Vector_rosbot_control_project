# 软件架构

```text
Gazebo / robot hardware
  ├─ scan, imu, odom ───────────────> SLAM / Nav2
  ├─ RGB + depth + camera_info ─────> perception
  └─ ros2_control <────────────────── base / manipulation

regions.yaml ──> navigation ───────────────┐
                                           │
perception ──> objects_map/counts/markers ─┼─> task_manager
                                           │
manipulation <── target PoseStamped ───────┘

diagnostics watches topics + TF; bringup provides the single entry point.
```

## 关键数据流

1. detector 产生相机坐标系下的检测。
2. 深度定位节点把 2D 框变为 3D 点，并保留采样时间。
3. TF2 将目标从相机光学坐标系变换到 `map`；计数器按类别和空间距离跨帧去重。
4. 最终对象以 `DetectedObjectArray`、`ObjectCountArray` 和 `MarkerArray` 发布。
5. 抓取前再把目标从 `map` 变换到 MoveIt planning frame，不能直接交换裸的 xyz。

期望 TF 树：

```text
map -> odom -> base_link -> cover_link -> arm joints -> end_effector_link
                         └-> camera_link -> camera_*_optical_frame
```

## 命名空间

团队上层接口统一放在 `/vector` 下。厂商接口保持原名，通过 launch remap 适配，避免直接修改厂商包。

## 安全边界

- Nav2 输出先进入 `/vector/cmd_vel_raw`，经限速与 watchdog 后才到 `/cmd_vel`。
- 机械臂伸出时，后续应由 task manager 禁止底盘导航。
- 导航开始前机械臂应处于 `stow`。
- 仿真和 RViz 验证通过后，才允许启用真实动作参数。

