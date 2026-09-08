# 接口约定

## 标准接口优先

| 用途 | ROS 2 接口 |
|---|---|
| 底盘速度 | `geometry_msgs/Twist` |
| 导航 | `nav2_msgs/action/NavigateToPose` |
| 图像/相机 | `sensor_msgs/Image`、`CameraInfo` |
| 机械臂轨迹 | `control_msgs/action/FollowJointTrajectory` |
| 夹爪 | `control_msgs/action/GripperCommand` |
| 可视化 | `visualization_msgs/MarkerArray` |
| 坐标变换 | TF2 + `PoseStamped` |

不要把 `sensor_msgs/JointState` 当作 ROS 2 机械臂控制命令；它表示关节状态。控制命令使用 action。

## 团队自定义接口

- `DetectedObjectArray.msg`：同一坐标系下的 3D 目标列表。
- `ObjectCountArray.msg`：裁判指定类别的确认计数。
- `SetTaskTargets.srv`：比赛开始前注入三个英文类别。
- `GetRegion.srv`：读取人工标注的命名区域。
- `NavigateToRegion.action`：按房间名导航。
- `ScanAndCount.action`：扫描、去重并冻结最终计数。
- `PickPlace.action`：抓取、抬升、放回的可取消状态机。

所有目标位姿必须明确 frame。检测数组中的每个 pose 都使用数组 header 的 frame 和 stamp。

## 初始话题

| 话题 | 类型 |
|---|---|
| `/vector/cmd_vel_raw` | `geometry_msgs/Twist` |
| `/cmd_vel` | `geometry_msgs/Twist` |
| `/vector/perception/detections_3d` | `DetectedObjectArray` |
| `/vector/perception/counts` | `ObjectCountArray` |
| `/vector/perception/markers` | `MarkerArray` |
| `/vector/competition/status` | `CompetitionStatus` |

