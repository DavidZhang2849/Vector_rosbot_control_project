# 仿真自动评分支持

本包把队友分享的 `answer_trigger.py`、`gazebo_odom.py` 接入当前源码树，并采用
当前项目已经具备的 `answer_writer` 输出官方格式 JSON。运行链路是：

```text
Gazebo 机器人真值里程计（仅仿真）
  -> AMCL 的 map 定位
  -> YOLO/深度产生 map 系物体坐标
  -> object_counter 多帧确认与去重
  -> answer_writer 同时写入 map 系 corners 和 objects
  -> 官方评分器统一做 map -> Gazebo world 刚体变换
```

真值里程计只读取机器人自身的 `/gazebo/dynamic_pose`，不读取 world/SDF、物品
名称或物品位姿。正式实机运行必须使用底盘/EKF 里程计，不得启动该节点。

## 角点配置与验证

人工标定值在 `config/living_room_corners.yaml`。使用官方评分器进行预检：

```bash
source ~/husarion_rosbot_ws/install/setup.bash
ros2 run vector_rosbot_scoring validate_corners \
  --scorer ~/vector_scoring/scoring/score_submission.py \
  --corners ~/husarion_rosbot_ws/src/vector_rosbot_control_project/\
vector_rosbot_scoring/config/living_room_corners.yaml
```

按当前官方评分器默认的 `0.15 m` 门限，验证结果为：

- 拟合旋转：`-0.004274 rad`（约 `-0.245°`）
- 拟合平移：`x=-1.038447 m, y=-2.016586 m`
- `C_0/C_1/C_2` 最大拟合残差：`0.079913 m`
- 独立验证点 `C_3` 残差：`0.063320 m`

四点均通过。`objects` 不要预先转换：它们必须与 corners 一样保持在 `/map`
坐标系中，由官方评分器对二者应用同一变换。可用 `validate_corners --point X Y`
查看任意 map 点经官方评分器换算后的 world 坐标。

## 独立 ROS 2 评分命令

先构建并 source 工作空间：

```bash
cd ~/husarion_rosbot_ws
colcon build --symlink-install --packages-select vector_rosbot_scoring \
  vector_rosbot_simulation vector_rosbot_bringup vector_rosbot_perception \
  vector_rosbot_navigation vector_rosbot_manipulation
source install/setup.bash
```

启动仿真与航点导航后，在另一个终端指定一个或多个物品。名称用英文逗号分隔，
不能为空或重复：

```bash
ros2 run vector_rosbot_scoring score_objects apple,bowl,coke_can
```

命令会调用 `/vector/perception/set_targets`、订阅保留最后一帧的
`/vector/perception/stable_objects` 与 `/vector/navigation/sequence_status`。导航器
在 `living_room_scantable_4.2` 的 2 秒观察结束时发布
`observation_complete:living_room_scantable_4.2`；评分节点收到后立即复制并冻结
稳定目标坐标，写出 corners + objects，再调用官方评分器。冻结后的视觉消息会被
忽略，因此评分命令必须在该航点观察结束前启动。

常用选项：

- `--group-number 2`：组号，默认 `1`。
- `--output-directory /absolute/dir`：答案目录。
- `--scorer PATH --ground-truth PATH`：官方评分器与真值文件。
- `--freeze-waypoint NAME`：修改冻结航点，默认 `living_room_scantable_4.2`。
- `--no-score`：只写答案，不调用评分器。

答案默认写到 `scoring_output/submissions/<组号>_answer.json`，日志在
评分器自己的 `scores.csv` 和 `score_details.json` 中。已有同组答案不会被覆盖。
官方目录附带的 `example_ground_truth.json` 只有 `apple`、`coke_can` 两类；其他
类别组合须通过 `--ground-truth` 选择类别完全匹配的裁判真值。
