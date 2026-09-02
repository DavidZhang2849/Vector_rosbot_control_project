# 比赛需求到软件模块的映射

本页是对提供资料的工程化摘要，不替代最终规则书。

| 规则需求 | 软件责任 |
|---|---|
| 激光雷达和/或 RGB-D、IMU、轮式里程计 | simulation/description 配置与 diagnostics 自检 |
| 赛前离线建图并命名区域 | mapping 保存地图与 `regions.yaml` |
| 自主到达客厅，不能手动点目标 | task_manager 调用 navigation |
| 正式世界增加临时障碍 | Nav2 costmap 必须使用实时 scan/depth |
| 指定三类物品识别和计数 | perception 的目标过滤、跟踪和去重 |
| 在 `/map` 下标记物品 | perception 发布 `MarkerArray` |
| 定位误差小于 10 cm | 相机标定、深度、TF 时间同步和定位验收 |
| 重复检测计为 FP | 稳定 tracking id、跨帧融合、最终结果只报一次 |
| 前往餐桌并抓取、抬起、放回 | navigation + manipulation 的分阶段 action |
| 比赛开始后不能人工干预 | 开始前配置、单一 start 接口、状态机和自动恢复 |
| 基础任务限时 8 分钟 | task_manager 的全局 deadline 和有限重试 |

评分优先级是：客厅导航 40 分、物品计数 30 分、餐桌导航 10 分、抓取目标识别 10 分、抓取 10 分。因此第一条稳定主线应是“导航到客厅 + 低 FP 的精确计数”，而不是先追求复杂抓取。

每个指定类别的计数得分为：

```text
max(0, 10 * TP / N - 2 * FP)
```

同一真值目标的重复检测也会成为 FP。这就是本仓库把“稳定 tracking id、跨帧去重、最终结果冻结”放在视觉主线中的原因。
