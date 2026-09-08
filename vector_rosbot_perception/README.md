# vector_rosbot_perception

当前包含三个教学节点：

- `image_observer`：确认相机输入，留下 detector TODO。
- `mock_detector`：不用相机也能发布确定的 3D 假目标。
- `object_counter`：目标过滤、置信度门限、跨帧空间去重、英文计数输出和 RViz Marker。

演示：

```bash
ros2 launch vector_rosbot_perception perception.launch.py \
  use_mock:=true start_image_observer:=false use_sim_time:=false

ros2 service call /vector/perception/set_targets \
  vector_rosbot_interfaces/srv/SetTaskTargets \
  "{target_classes: [cola, bowl, windex_bottle]}"
```

真实视觉的下一步：

1. 检测器发布 2D 框和英文类别，同时发布带框图像。
2. 同步 RGB、depth、CameraInfo，把框中心/掩膜投影为相机坐标 3D 点。
3. 使用图像采样时间的 TF 将点转到 `map`。
4. 发布 `DetectedObjectArray` 给现有 counter。
5. 用真值测量定位误差和 FP；不要靠调大去重距离掩盖标定问题。

