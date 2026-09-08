# vector_rosbot_interfaces

团队模块之间的“合同”。修改这里会影响多个 package，应先单独提交接口 PR，再让其他分支更新。

原则：

- 底盘、图像、导航、机械臂轨迹尽量使用标准 ROS 2 接口。
- 自定义接口只描述比赛业务，例如命名区域、扫描计数和抓放流程。
- 位姿必须携带坐标系和时间戳。
- action 的调用方必须处理 reject、cancel、timeout 和失败结果。

