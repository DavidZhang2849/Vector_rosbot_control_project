# vector_rosbot_navigation

`named_navigation_client` 读取 `regions.yaml`，把房间名转换成 Nav2 的 `NavigateToPose` goal。

```bash
ros2 launch vector_rosbot_navigation navigation.launch.py
ros2 topic pub --once /vector/navigation/request_region std_msgs/msg/String \
  "{data: living_room_scan}"
```

默认不会启动 Nav2，也不会接受未经实测的示例坐标。完成地图后：

1. 将地图 YAML 的绝对路径传给 `map:=...`。
2. 复制并维护一份完整 Nav2 参数文件，再用 `params_file:=...` 传入。
3. 将 `regions.yaml` 的坐标实测后标成 `verified: true`。
4. 将 Nav2 的输出 remap 到 `/vector/cmd_vel_raw`。

最先优化零碰撞和穿门稳定性，再优化时间。

