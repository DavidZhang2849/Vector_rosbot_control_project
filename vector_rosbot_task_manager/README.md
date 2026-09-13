# vector_rosbot_task_manager

状态机预留了完整比赛顺序：

```text
WAITING_FOR_TARGETS -> READY -> NAVIGATING_TO_LIVING_ROOM
-> SCANNING_AND_COUNTING -> REPORTING
-> NAVIGATING_TO_TABLE -> SELECTING_GRASP_TARGET
-> PICKING_AND_PLACING -> DONE
```

目前 `dry_run: true` 时只按时间推进并输出状态，不控制机器人；`dry_run: false` 会停在第一真实状态，等待开发者接入 action 客户端。

手动演示：

```bash
ros2 service call /vector/competition/set_targets \
  vector_rosbot_interfaces/srv/SetTaskTargets \
  "{target_classes: [cola, bowl, windex_bottle]}"
ros2 service call /vector/competition/start std_srvs/srv/Trigger "{}"
```

下一步按顺序接入：

1. `NavigateToRegion` action 的结果回调。
2. `ScanAndCount` action 的最终冻结结果。
3. 可选餐桌导航与 `PickPlace`。
4. 各阶段 timeout、有限重试和失败降级。

比赛开始后 targets 会锁定。实际下发方式仍需赛前向裁判确认。

## 评分结果保护

`answer_writer` 随 `task_manager.launch.py` 启动，但默认不写文件。它只接受
动态目标类别、`/vector/perception/stable_objects` 中的 `map` 坐标和真实观测到的
`/vector/perception/corner_observations`，不会读取 Gazebo world/SDF。未提供四个
`C_0` 至 `C_3` 角点时，除非已独立验证 map 与 Gazebo 坐标重合，否则它会拒绝写
JSON。启用写入还必须显式给出正整数 `group_number` 和一个已存在的绝对输出目录；
已有答案文件永远不会被覆盖。
