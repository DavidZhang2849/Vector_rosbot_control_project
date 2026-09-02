# vector_rosbot_base_control

`velocity_limiter` 把上层的 `/vector/cmd_vel_raw` 限速后转发到 `/cmd_vel`。如果上层节点失联，它会在超时后发布零速度。

`safe_motion_demo` 是资格认证阶段的最小运动示例，默认 `enabled: false`。只应在没有障碍的仿真中显式启用：

```bash
ros2 run vector_rosbot_base_control safe_motion_demo --ros-args -p enabled:=true
```

后续接入 Nav2 时，把 Nav2 的 cmd_vel 输出 remap 到 `/vector/cmd_vel_raw`，不要绕过 limiter。

