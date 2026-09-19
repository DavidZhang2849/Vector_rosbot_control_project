# Vector ROSbot Control Project

这是 Vector 队用于 2026 东南大学 RoboCup@Home 校赛的 ROS 2 中央仓库。它只保存团队自研的上层代码；ROSbot、OpenMANIPULATOR-X、Gazebo 等厂商代码通过 `dependencies.repos` 管理，不复制进本仓库。

当前版本已接入 DWB 实时避障导航、九航点 RGB-D YOLO 三维识别、自动评分 JSON
和指定物品机械臂抓取。相机与 YOLO 在巡检期间全程开启；各阶段由操作员按下述
四条 ROS 2 命令依次启动。

## 比赛仿真手动指令链

每个终端先执行：

```bash
source /opt/ros/humble/setup.bash
source ~/wpr_ros2_ws/install/setup.bash
source ~/husarion_rosbot_ws/install/setup.bash
```

### 1. 启动仿真、Nav2、视觉与真值里程计

`gz_world` 是唯一必填参数，必须给出绝对路径：

```bash
ros2 launch vector_rosbot_bringup waypoint_inspection.launch.py \
  gz_world:=/home/steno/wpr_ros2_ws/src/wpr_simulation_ros2/worlds/example.world
```

该入口默认使用 `/odometry/ground_truth`，并保证不会同时启动轮式
`odom -> base_link` 发布者。可选参数包括：

- `rviz:=false`：不启动 RViz。
- `gz_headless_mode:=true`：不显示 Gazebo GUI。
- `model_path:=/absolute/best.pt`：覆盖默认 YOLO 权重。
- `odom_source:=wheels odom_topic:=/odometry/wheels`：改用轮式里程计。

### 2. 启动九航点巡检

等待 Nav2 就绪后，在第二个终端执行；仿真时间已作为该可执行程序的默认值：

```bash
ros2 run vector_rosbot_navigation sequential_waypoint_navigator
```

可用 `--ros-args -p wait_seconds:=8.0` 修改每个航点的观察时间。保持该终端运行，
每个航点的观察结束状态都会发布给评分节点。

### 3. 指定任意数量的物品，自动写答案并评分

航点导航启动后，尽快在第三个终端输入一个或多个英文类别名。类别使用英文逗号
分隔，不能为空，并且规范化后的名称不能重复：

```bash
ros2 run vector_rosbot_scoring score_objects apple,bowl,coke_can
```

该命令会把目标类别下发给计数器，并保留巡检过程中已经观察到的目标。默认在第八
个巡检航点 `living_room_scantable_4.2` 的 2 秒观察结束时冻结稳定目标坐标，立即
写入 `scoring_output/submissions/1_answer.json` 并调用官方评分器。冻结后产生的
视觉结果不会再进入本次 JSON。评分命令必须在该冻结时刻之前启动；若到整段导航
结束仍未收到冻结事件，命令会报错退出，不会拿更晚的视觉结果补写答案。

评分入口的可选参数：

- `--group-number 2`：修改答案文件中的组号，默认 `1`。
- `--output-directory /absolute/dir`：修改答案目录。
- `--ground-truth /absolute/truth.json`：选择本轮真值。
- `--scorer /absolute/score_submission.py`：选择官方评分程序。
- `--freeze-waypoint NAME`：修改冻结航点，默认 `living_room_scantable_4.2`。
- `--no-score`：只写答案，不运行本地评分。

官方目录自带的 `example_ground_truth.json` 仅包含 `apple`、`coke_can` 两类，适合
旧示例而不适合其他类别组合。正式评分时用 `--ground-truth` 指向裁判提供、且类别
与本次输入名称完全一致的真值文件；仅验证写答案链路时可使用 `--no-score`。

### 4. 到达最终航点后抓取指定物品

在评分 JSON 已写出且底盘停止后，在第四个终端输入一个物品名称：

```bash
ros2 run vector_rosbot_manipulation pick_object apple
```

该命令默认实际执行机械臂和夹爪动作。首次验证新物品或新场景时先使用
`--plan-only`，只规划、不运动：

```bash
ros2 run vector_rosbot_manipulation pick_object apple --plan-only
```

```bash
ros2 run vector_rosbot_manipulation recover_to_dining_table
```

运行时可检查：

```bash
ros2 topic echo /vector/navigation/sequence_status
ros2 topic echo /vector/perception/counts
ros2 topic echo /vector/perception/stable_objects
```

## 技术栈选择

- Ubuntu 22.04
- ROS 2 Humble
- Gazebo Fortress / ros_gz
- Nav2 与 SLAM Toolbox（后续导航主线）
- MoveIt 2 与 `ros2_control`（OpenMANIPULATOR-X 主线）
- Python 3 优先，性能敏感节点以后可改为 C++

比赛资料同时允许 ROS 1 Noetic，但当前工作区的 `rosbot_ros` 和 `open_manipulator_x` 都是 ROS 2 Humble 包。因此本仓库不会混入 ROS 1 的 catkin、`rostopic` 或 MoveIt 1 API。机械臂建议文档中的抓取流程和 TF 思想会保留，并改用 ROS 2 接口实现。

## 仓库里有什么

| Package | 职责 | 当前状态 |
|---|---|---|
| `vector_rosbot_interfaces` | 团队统一的 msg/srv/action | 可构建的接口定义 |
| `vector_rosbot_base_control` | `cmd_vel` 限速、超时停车、安全运动示例 | 可运行 |
| `vector_rosbot_mapping` | SLAM 入口、地图和命名区域 | 初始配置与区域服务 |
| `vector_rosbot_navigation` | RViz 点选目标、AMCL 定位、costmap 避障、房间名目标 | DWB + Gazebo 实时小障碍扫描已配置，见[使用说明](vector_rosbot_navigation/README.md) |
| `vector_rosbot_perception` | RGB-D YOLO、三维定位、多帧确认、去重计数、RViz Marker | 仿真实时链路可运行；比赛精度取决于自训练权重 |
| `vector_rosbot_manipulation` | 机械臂轨迹示例、抓放 action | 安全示例与 mock server |
| `vector_rosbot_task_manager` | 8 分钟比赛流程状态机 | dry-run 骨架 |
| `vector_rosbot_diagnostics` | 话题与 TF 就绪检查 | 可运行 |
| `vector_rosbot_description` | 团队自定义传感器/安装 TF overlay | 示例 Xacro |
| `vector_rosbot_simulation` | ROSbot XL + 机械臂仿真入口 | 厂商 launch 包装层 |
| `vector_rosbot_bringup` | demo 和整场比赛的一键启动入口 | 初始 launch |
| `vector_rosbot_scoring` | 仿真真值里程计、角点发布、自动答案触发与评分预检 | 本机仿真可用，见[使用说明](vector_rosbot_scoring/README.md) |

系统关系和话题命名见 [docs/architecture.md](docs/architecture.md)，自定义接口见 [docs/interfaces.md](docs/interfaces.md)。

## 第一次使用

假设本仓库位于 `~/husarion_rosbot_ws/src/vector_rosbot_control_project`：

```bash
cd ~/husarion_rosbot_ws
source /opt/ros/humble/setup.bash

# 仅当工作区还没有这些厂商依赖时执行。已有目录不要重复导入。
vcs import src < src/vector_rosbot_control_project/dependencies.repos

rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

也可以先运行：

```bash
./src/vector_rosbot_control_project/scripts/check_environment.sh
./src/vector_rosbot_control_project/scripts/build.sh
```

### 不启动 Gazebo的接口演示

```bash
source ~/husarion_rosbot_ws/install/setup.bash
ros2 launch vector_rosbot_bringup demo.launch.py
```

这个 demo 使用假检测和假抓取，不会移动底盘或机械臂。另开终端可查看：

```bash
ros2 topic echo /vector/perception/counts
ros2 topic echo /vector/competition/status
```

### 启动 ROSbot XL 机械臂仿真

```bash
ros2 launch vector_rosbot_simulation rosbot_simulation.launch.py
```

默认使用本机 WPR `example.world`，世界及模型路径已配置在启动文件中，无需运行 `run.sh`，详见 [仿真启动说明](vector_rosbot_simulation/README.md)。比赛群文件中的正式/预发世界不提交到 Git；取得后按 [vector_rosbot_simulation/worlds/README.md](vector_rosbot_simulation/worlds/README.md) 配置。

## 建议的开发顺序

1. 跑通依赖、Gazebo、RViz，检查 `/tf`、`/odom`、`/scan` 和相机话题。
2. 验证底盘最小运动和机械臂最小动作，完成资格认证。
3. 离线建图并填写 `regions.yaml`，跑通 Nav2 到客厅；优先做到零碰撞。
4. 先用 mock detection 串通计数与 Marker，再接真实 RGB-D 检测。
5. 做跨帧去重、深度定位、相机外参和 map 坐标变换；验收误差要小于 10 cm，并尽量避免 FP。
6. 跑通固定已知位姿的 `home → pregrasp → approach → close → lift → place → stow`。
7. 将视觉的 `PoseStamped` 接到 MoveIt 2 抓取 action。
8. 由 task manager 串起客厅导航、扫描计数、餐桌导航和抓取，加入超时、有限重试和日志。
9. 对多个物品随机摆放和临时障碍做完整回归，确保基础任务在 8 分钟内完成。

更细的验收标准见 [docs/development_roadmap.md](docs/development_roadmap.md)。

## 首次发布到 GitHub

本地目录已经初始化为 `main` 分支，但没有替你们创建远端或提交。团队确定仓库地址、维护者邮箱和开源协议后执行：

```bash
cd ~/husarion_rosbot_ws/src/vector_rosbot_control_project
git add .
git commit -m "chore: initialize ROS 2 project"
git remote add origin <TEAM_GITHUB_REPOSITORY_URL>
git push -u origin main
```

不要从外层 `src` 仓库再次 `git add vector_rosbot_control_project`；这个目录应作为独立仓库克隆和提交。

## 协作约定

- 从 `main` 创建短期功能分支，例如 `feature/object-deduplication`。
- 一个 Pull Request 尽量只解决一个问题。
- `main` 必须保持可构建；提交前运行 `scripts/build.sh`。
- 不提交 `build/`、`install/`、`log/`、模型权重、数据集、rosbag 或本机配置。
- 优先修改本仓库；确实需要改厂商包时，单独 fork 对应仓库并在 `dependencies.repos` 固定分支或提交。

完整流程见 [CONTRIBUTING.md](CONTRIBUTING.md)。

## 资料与重要提醒

仓库规划参考了：

- `SEU2026校赛规则书-v4.pdf`
- `RoboCup@Home校赛机械臂技术建议-v3.pdf`
- [RoboCup@Home 校赛信息汇总](https://zhao1231111.github.io/seu-robocup-home-webpage/)

规则书要求比赛开始后完全自主，但“裁判下发三种英文目标名称”的具体输入方式仍应赛前向裁判确认。本项目预留 `SetTaskTargets.srv`，设计为开始前设置并在开始后锁定；不要擅自假设比赛中允许键盘输入。
