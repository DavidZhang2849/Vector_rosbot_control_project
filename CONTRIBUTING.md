# 协作开发指南

## 分支

```bash
git switch main
git pull --ff-only
git switch -c feature/short-description
```

推荐前缀：`feature/`、`fix/`、`docs/`、`test/`。分支按功能命名，不按成员姓名长期分叉。

## 提交前

1. 只格式化和修改自己负责的文件。
2. 从工作区根目录运行 `colcon build --symlink-install`。
3. 对改动包运行 `colcon test --packages-select <package>`。
4. 检查 `git diff --check` 和 `git status`。
5. 在 PR 中写清测试方法、实际结果和仍未完成的 TODO。

## ROS 代码约定

- 节点、话题、frame 和参数使用小写 snake_case。
- 坐标数据必须携带 `header.frame_id` 和时间戳。
- 模块间优先使用标准 ROS 2 消息；只有比赛语义无法表达时才使用 `vector_rosbot_interfaces`。
- 参数放 YAML，禁止把地图坐标、串口、模型路径和速度写死在代码中。
- 会运动的节点必须有速度/工作空间限制、超时停车或取消路径，并默认不主动运动。
- 日志说明“发生了什么”和“接下来检查什么”，不要在高频回调中刷屏。

## 完成定义

一个功能至少应具有：清晰入口、参数说明、失败日志、最小测试步骤，以及 README 中对应状态更新。涉及导航或抓取时，还应留下录屏或 rosbag 的复现信息，但大文件不要提交进 Git。

