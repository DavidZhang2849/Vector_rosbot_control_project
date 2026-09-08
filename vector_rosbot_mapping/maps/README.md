# Maps

这里保存团队生成的小型地图文件，例如：

```text
competition_map.yaml
competition_map.pgm
```

建图只在赛前进行。保存示例：

```bash
ros2 run nav2_map_server map_saver_cli -f competition_map
```

正式比赛开始后禁止键鼠干预，因此 teleop 不应出现在比赛 bringup 中。地图生成后，还要在 `config/regions.yaml` 填入并实测客厅扫描位和餐桌接近位。

