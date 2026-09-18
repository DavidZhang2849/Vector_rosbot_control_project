# vector_rosbot_mapping

本包负责两个独立但相关的工作：

1. 使用 SLAM Toolbox 进行赛前离线建图。
2. 用 `regions.yaml` 保存人工核验的房间/桌面接近位。

运行：

```bash
ros2 launch vector_rosbot_mapping mapping.launch.py
```

另开终端使用 teleop 时，应把速度发送到 `/vector/cmd_vel_raw` 并经过 limiter。示例坐标全部标记为 `verified: false`，不能直接用于比赛。

## 航点膨胀层检查

`regions.yaml` 保存的是底盘目标位姿；只有落在 costmap 膨胀层（`nav2_params.yaml`
中 `inflation_layer.inflation_radius`）之外，NavFn 才能稳定找到目标格，否则航点
导航会偶发规划卡顿。改动航点或膨胀半径后，用脚本复核：

```bash
# 只报告：按 nav2_params.yaml 当前半径检查八个航点
python3 src/vector_rosbot_control_project/scripts/adjust_regions_clearance.py

# 更严的合格线：目标格及其 8 邻域代价都必须为 0
python3 src/vector_rosbot_control_project/scripts/adjust_regions_clearance.py --strict

# 把不合格点微移到最近的“膨胀层外 + 3x3 保护带”安全区（方向不变）
python3 src/vector_rosbot_control_project/scripts/adjust_regions_clearance.py --strict --write
```

脚本复刻 `nav2_costmap_2d::InflationLayer` 的整数栅格判定
（`cellDistance = ceil(radius / resolution)`），默认从 `nav2_params.yaml` 读取半径，
退出码非 0 表示仍有航点不在安全区；`--all-regions` 检查全部区域，
`--inflation-radius` 做假设分析，`--strict` 把“目标格及其 8 邻域代价均为 0”作为
合格线（默认只要求目标格自身代价为 0）。

当前 0.55 m（11 格）下八个航点都满足“目标格及其 8 邻域代价为 0”，
`1.1/2.1` 已按此标准微移（位移 5.8 / 27.4 cm，朝向不变）。


