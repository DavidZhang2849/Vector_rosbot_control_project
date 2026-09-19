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
# 只报告：按 nav2_params.yaml 当前半径检查全部可导航航点
python3 src/vector_rosbot_control_project/scripts/adjust_regions_clearance.py

# 更严的合格线：目标格及其 8 邻域代价都必须为 0
python3 src/vector_rosbot_control_project/scripts/adjust_regions_clearance.py --strict

# 把不合格点微移到最近的“膨胀层外 + 3x3 保护带”安全区（方向不变）
python3 src/vector_rosbot_control_project/scripts/adjust_regions_clearance.py --strict --write
```

脚本复刻 `nav2_costmap_2d::InflationLayer` 的整数栅格判定
（`cellDistance = ceil(radius / resolution)`），默认从 `nav2_params.yaml` 读取半径，
退出码非 0 表示仍有航点不在安全区；默认检查本文件里全部可导航区域
（`verified: true` 且 `navigate != false`），`--all-regions` 连 `start` 一起检查，
`--inflation-radius` 做假设分析，`--strict` 把“目标格及其 8 邻域代价均为 0”作为
合格线（默认只要求目标格自身代价为 0）。

当前 0.55 m（11 格）下九个巡检航点都满足“目标格及其 8 邻域代价为 0”。

## 航点顺序

顺序巡检同样以本文件为准：`sequential_waypoint_navigator` 按文件顺序导航所有
`verified: true` 且 `navigate != false` 的区域，不必在别处再维护一份航点列表；
`verified: false` 可临时禁用某一位姿。`start` 是 `(0,0,0)` 起点标记（不是 spawn
位姿），`navigate: false` 使它不参与巡检。`maps/regions_waypoints.png` 是当前全部
巡检航点的位置与朝向示意图。


