# Gazebo + YOLO RGB-D 视觉测试启动说明

本文用于在 Ubuntu 22.04 / ROS 2 Humble 中启动 `vision_test.world`、YOLO、深度配准和 RViz 可视化。Gazebo/RViz 与 YOLO 是两个独立的 ROS 2 launch：每次关闭终端、停止 launch 或重启后，都需要重新执行相应终端的命令。

## 前置条件

- 工作区已构建：`cd /home/david/husarion_rosbot_ws && source /opt/ros/humble/setup.bash && colcon build --symlink-install`；
- YOLO 权重存在：`/home/david/husarion_rosbot_ws/perception_data/wpr_yolo/weights/best.pt`；
- `depth_image_proc` 已安装。若以下命令失败，安装一次：

  ```bash
  sudo apt install ros-humble-depth-image-proc
  ```

## 终端 A：启动视觉测试世界、机器人与 RViz

```bash
cd /home/david/husarion_rosbot_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=72

ros2 launch vector_rosbot_simulation rosbot_simulation.launch.py \
  gz_world:=/home/david/husarion_rosbot_ws/src/wpr_simulation_ros2/worlds/vision_test.world
```

保持此终端运行。该命令会启动 Gazebo、RViz、机器人、相机、深度相机、TF 和控制器，但**不会启动 YOLO**。

不需要 RViz 时可加 `rviz:=false`；正常查看 YOLO 时不要加该参数。

## 终端 B：启动深度配准与 YOLO

在终端 A 已经显示 Gazebo 且相机开始发布后，另开一个终端运行：

```bash
cd /home/david/husarion_rosbot_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=72

export PYTHONPATH=/home/david/husarion_rosbot_ws/perception_data/wpr_yolo/source/ultralytics:/home/david/husarion_rosbot_ws/perception_data/wpr_yolo/.venv/lib/python3.10/site-packages:$PYTHONPATH

python3 -c 'from ultralytics import YOLO; print("Ultralytics OK")'
test -r /home/david/husarion_rosbot_ws/perception_data/wpr_yolo/weights/best.pt

ros2 launch vector_rosbot_perception yolo_tf_debug.launch.py \
  model_path:=/home/david/husarion_rosbot_ws/perception_data/wpr_yolo/weights/best.pt \
  target_frame:=base_link
```

`yolo_tf_debug.launch.py` 会同时启动 `depth_image_proc` 的深度配准和 `rgbd_yolo_node`。不要在另一个终端重复启动 `depth_registration.launch.py`，也不要同时启动 `perception.launch.py use_yolo:=true`，否则会重复发布检测结果。

## RViz 中查看 YOLO

终端 A 的 RViz 打开后：

1. 添加 `Image` 显示项，Topic 选择 `/vector/perception/debug_image`，可查看带 YOLO 框的图像。
2. 添加 `MarkerArray` 显示项，Topic 选择 `/vector/perception/debug_markers`。
3. 将 Fixed Frame 设为 `base_link`，与本说明中的 `target_frame:=base_link` 保持一致。

`debug_image` 会显示 2D 检测框；只有通过深度、支撑面和几何过滤的检测才会发布为 3D 结果与 Marker。

## 启动后检查

在终端 B 或第三个已设置相同环境的终端运行：

```bash
ros2 node list | grep rgbd_yolo_node
ros2 topic hz /overhead_camera/color/image_raw
ros2 topic hz /overhead_camera/aligned_depth_to_color/image_raw
ros2 topic hz /vector/perception/debug_image
ros2 topic echo /vector/perception/detections_3d --once
```

预期结果：

- `/rgbd_yolo_node` 出现在节点列表中；
- 彩色、对齐深度及 `/vector/perception/debug_image` 都持续发布；
- 检测到目标并拥有有效深度和图像时刻 TF 时，`/vector/perception/detections_3d` 输出 3D 检测。

## 常见问题

- **RViz 没有 YOLO 框**：确认终端 B 正在运行，`ros2 node list | grep rgbd_yolo_node` 有输出；随后在 RViz 添加 `/vector/perception/debug_image`，它不是 Gazebo 原始相机话题。
- **没有对齐深度话题**：确认 `ros-humble-depth-image-proc` 已安装，并确认终端 B 的 launch 没有报错。
- **有框但没有 Marker/3D 消息**：检查对齐深度、相机 TF、物体是否在相机视野内；被 `surface rejected` 或 `geometry rejected` 标记的框不会发布 3D 坐标。
- **找不到 `ultralytics` 或权重**：重新执行终端 B 中的 `PYTHONPATH` 和 `test -r` 命令。
- **想使用 `map` 坐标**：仅在已验证 `map -> odom -> base_link` 覆盖图像时间戳时，把终端 B 的 `target_frame:=base_link` 改为 `target_frame:=map`。

此测试世界仅用于视觉回归。物体位置必须由相机、深度和 TF 获取，不能从 world/SDF 读取或用于评分答案。

## 继续：启用 map 去重（不生成答案文件）

先在终端 C 启动 SLAM，确认 map TF 可用：

```bash
cd /home/david/husarion_rosbot_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=72

ros2 launch vector_rosbot_mapping mapping.launch.py
```

另开终端确认 `map -> base_link` 存在：

```bash
ros2 run tf2_ros tf2_echo map base_link
```

只有当该变换在相机图像时间戳可用时，才停止终端 B 中的普通 YOLO launch，并
改为下面的命令。它会把 YOLO 检测转换到 `map`，并启动跨帧去重计数器；
`minimum_observations: 3` 意味着同一物体至少被看见三次才会出现在稳定结果中。

```bash
cd /home/david/husarion_rosbot_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=72
export PYTHONPATH=/home/david/husarion_rosbot_ws/perception_data/wpr_yolo/source/ultralytics:/home/david/husarion_rosbot_ws/perception_data/wpr_yolo/.venv/lib/python3.10/site-packages:$PYTHONPATH

ros2 launch vector_rosbot_perception yolo_tf_debug.launch.py \
  model_path:=/home/david/husarion_rosbot_ws/perception_data/wpr_yolo/weights/best.pt \
  target_frame:=map \
  start_counter:=true
```

再开终端 D 启动动态目标服务和默认关闭的答案写入器：

```bash
cd /home/david/husarion_rosbot_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=72

ros2 launch vector_rosbot_task_manager task_manager.launch.py
```

由裁判发布类别后，将类别原样交给任务服务。例如仅测试 apple：

```bash
ros2 service call /vector/competition/set_targets \
  vector_rosbot_interfaces/srv/SetTaskTargets \
  "{target_classes: [apple]}"
```

检查实时去重结果（不读取 Gazebo world，也不写 JSON）：

```bash
ros2 topic echo /vector/perception/stable_objects
ros2 topic echo /vector/perception/counts
```

`stable_objects` 的 `header.frame_id` 必须是 `map`。出现 `RESULT apple: 1`
代表当前视角重复看到同一苹果后只保留了一个稳定位置；它不是评分答案。

## 提交保护

`answer_writer` 已接入比赛启动，但默认 `write_answers:=false`。即使后续显式
开启，它也只接收 `/vector/perception/stable_objects`、动态目标类别和真实的
`/vector/perception/corner_observations`；不会读取 world/SDF，且拒绝覆盖已有
`<group_number>_answer.json`。在角点观测来源完成并实机验证前，不要开启写入。
