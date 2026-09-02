# 分阶段开发路线

每一阶段都应先完成验收，再进入下一阶段。不要同时改导航、视觉和机械臂而失去可复现基线。

## 0. 环境与接口

- 将 package 中的占位维护者邮箱和 `TODO` license 换成团队决定。
- `colcon build` 全部通过。
- Gazebo、RViz 和 ROSbot XL manipulation 模型可启动。
- diagnostics 能看到 scan、odom、camera 和关键 TF。

## 1. 最小运动

- 底盘低速前进、旋转并由 watchdog 自动停车。
- 机械臂在仿真中到 home/stow，夹爪可开合。
- 所有动作默认关闭且有明确启用参数。

## 2. 建图和区域

- 遥控完成离线建图并保存地图。
- 在 `regions.yaml` 填入起点、客厅、餐桌候选位姿。
- 重启后 AMCL 定位稳定；自动到客厅全程无碰撞。

## 3. 假视觉联调

- mock detector → 去重 → count → RViz Marker 全链路可见。
- 三个目标类别能在开始前设置，开始后锁定。
- 相同 tracking id 或近邻重复观测不会重复计数。

## 4. 真实视觉与 3D 定位

- 图像输出带框和英文类别。
- RGB/depth/CameraInfo 时间同步。
- camera → map 的 TF 使用图像时间戳。
- 多次随机摆放测得目标中心误差 < 10 cm。
- 优先减少 FP；最终报告前冻结稳定结果。

## 5. 固定位姿抓放

- 加入桌面和底盘碰撞体。
- 依次通过 stow、pregrasp、approach、close、lift、place、retreat。
- 每一步检查 action 结果，支持超时、取消和安全回收。

## 6. 视觉抓取

- map 下目标正确转换到 MoveIt planning frame。
- 根据物体尺寸选择夹爪开口和抓取偏移。
- 完成明显抬离桌面并稳定放回。

## 7. 全流程

- 一次 start 后不再依赖键鼠。
- 基础任务 8 分钟全局超时；重试次数有限。
- 正式环境加入两个临时障碍仍能重新规划。
- 保存终端结果、状态时间线、Marker 和带框画面。
- 用多个世界随机种子重复测试，记录成功率和平均耗时。
