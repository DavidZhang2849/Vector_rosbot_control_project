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
