# Maps

`example_map.yaml` 与 `example_map.pgm` 是当前 WPR `example.world` 的唯一基准
占据栅格，costmap、AMCL、仿真雷达和命名区域均应使用它。

后续为其他场景建图时使用不同的、明确对应场景的名称，例如：

```text
competition_map.yaml
competition_map.pgm
```

建图只在赛前进行。保存示例：

```bash
ros2 run nav2_map_server map_saver_cli -f competition_map
```

正式比赛开始后禁止键鼠干预，因此 teleop 不应出现在比赛 bringup 中。地图生成后，还要在 `config/regions.yaml` 填入并实测客厅扫描位和餐桌接近位。

## 航点示意图

`regions_waypoints.png` 是 `../config/regions.yaml` 中全部巡检航点的位置与朝向
示意图：编号圆点为 `verified: true` 且 `navigate != false` 的航点（顺序、坐标、
yaw 均取自该文件），实线箭头指向到达后的正前方，虚线箭头是到达停留后原地转向的
额外朝向（`extra_orientations`）；`start` 标注为起点标记、不参与巡检。
改动航点后重新生成：

```bash
python3 src/vector_rosbot_control_project/scripts/render_regions_map.py
```

