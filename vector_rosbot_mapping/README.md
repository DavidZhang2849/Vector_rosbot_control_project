# vector_rosbot_mapping

本包负责两个独立但相关的工作：

1. 使用 SLAM Toolbox 进行赛前离线建图。
2. 用 `regions.yaml` 保存人工核验的房间/桌面接近位。

运行：

```bash
ros2 launch vector_rosbot_mapping mapping.launch.py
```

另开终端使用 teleop 时，应把速度发送到 `/vector/cmd_vel_raw` 并经过 limiter。示例坐标全部标记为 `verified: false`，不能直接用于比赛。

