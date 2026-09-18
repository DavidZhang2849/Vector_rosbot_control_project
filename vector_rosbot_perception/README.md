# vector_rosbot_perception

本包负责比赛中的目标检测、RGB-D 三维定位、跨帧跟踪与去重、计数、
RViz 可视化，以及向抓取模块提供带坐标系的目标位姿。

完整视觉链路为：

```text
Gazebo RGB-D camera
  -> RGB/depth/CameraInfo 时间同步
  -> YOLO 2D 检测或实例分割
  -> 深度过滤与相机坐标系 3D 定位
  -> 使用图像时间戳完成 camera -> map TF 变换
  -> 多帧确认、跟踪和跨视角去重
  -> 计数、Marker、ScanAndCount 结果和抓取目标位姿
```

## 当前状态

当前包含以下节点：

- `image_observer`：确认相机输入，留下 detector TODO。
- `mock_detector`：不用相机也能发布确定的 3D 假目标。
- `object_counter`：目标过滤、置信度门限、跨帧空间去重、英文计数输出和 RViz Marker。
- `rgbd_yolo_node`：RGB、已配准深度和 RGB CameraInfo 同步后，使用 YOLO 进行
  2D 检测、深度中位数定位，并按原始图像时间戳转换到指定 TF frame。

截至 2026-09-12，仿真 RGB-D 相机、深度到彩色光学坐标系的配准、YOLO 推理、
图像时间戳 TF、`map` 三维坐标、多帧确认和跨航点空间去重均已跑通。识别节点
默认关闭图像订阅，由航点导航器只在每个到点后的 5 秒停留期打开。当前仍缺少
评分答案 JSON 导出、`ScanAndCount` action server 和抓取目标姿态估计；比赛识别
精度仍取决于团队专用权重，通用 COCO 权重只能验证运行链路。

## 航点联动运行

首次配置视觉环境时，正常有管理员权限的 Humble 主机可安装：

```bash
sudo apt install ros-humble-depth-image-proc
python3 -m pip install --user --index-url https://download.pytorch.org/whl/cpu \
  torch==2.3.1 torchvision==0.18.1
python3 -m pip install --user numpy==1.24.4 opencv-python==4.10.0.84 \
  ultralytics==8.4.143
```

本机没有 sudo 权限，因此 `depth_image_proc` 已安装到
`~/.local/ros-depth-image-proc/opt/ros/humble`；本包的配准 launch 会自动发现该
前缀。可用 `scripts/check_environment.sh --perception` 验证 Python 依赖、模型和
配准组件。

```bash
export VECTOR_YOLO_MODEL=/absolute/path/to/best.pt
ros2 launch vector_rosbot_bringup waypoint_inspection.launch.py \
  gz_world:=/absolute/path/to/world.sdf
```

`yolo_tf_debug.yaml` 默认使用 0.35–1.80 m 有效深度、检测框几何尺寸、支撑环
深度双峰、局部桌面平面/凸包、支撑面凸起量和地图高度过滤 YOLO 候选。
`object_counter` 只跟踪置信度大于等于 0.80 的候选，并要求目标在 `map` 平面
0.12 m 范围内累计观测至少 3 帧后才进入稳定计数。同一空间邻域发生类别抖动时，
最终类别、坐标和 Marker 由历次观测中置信度最高的结果决定。相机门控服务为
`/vector/perception/set_enabled`。

当前低误检与自动评测阶段的独立实施提示词位于
`../docs/perception_phase_a_prompt.md`。

## 当前 mock 演示

```bash
ros2 launch vector_rosbot_perception perception.launch.py \
  use_mock:=true start_image_observer:=false use_sim_time:=false

ros2 service call /vector/perception/set_targets \
  vector_rosbot_interfaces/srv/SetTaskTargets \
  "{target_classes: [coke_can, bowl, windex_bottle]}"
```

## 真实视觉的最短接入路径

1. 检测器发布 2D 框和英文类别，同时发布带框图像。
2. 同步 RGB、depth、CameraInfo，把框中心/掩膜投影为相机坐标 3D 点。
3. 使用图像采样时间的 TF 将点转到 `map`。
4. 发布 `DetectedObjectArray` 给现有 counter。
5. 用真值测量定位误差和 FP；不要靠调大去重距离掩盖标定问题。

## 自动评分接口与当前 Demo 结论

组委会的 `scoring` 程序只读取答案 JSON，不读取 RViz Marker、检测框、三维
调试消息或单独的计数消息。当前系统可以作为以下实时视觉初版 Demo：

```text
Gazebo RGB-D -> YOLO -> 深度 -> base_link 坐标 -> RViz/ROS 2 输出
```

当前系统还不能作为可提交给评分器的完整 Demo，因为评分链路还缺少：

```text
map 坐标 -> 多帧确认 -> 跨位置去重 -> 结果冻结 -> 自动答案 JSON
```

| 评分要求 | 当前状态 | 是否满足 |
|---|---|---|
| 正确识别指定类别 | 苹果稳定，可乐罐仍会错分类 | 不满足，需补真实视角数据 |
| 输出物体中心 `x、y` | 已输出 `map` 三维坐标 | 满足运行链路，仍需做真值误差标定 |
| 使用观测时间的 TF | `rgbd_yolo_node` 已实现 | 满足 |
| 只保留裁判发布类别 | YOLO YAML 当前列出全部候选类别 | 不满足 |
| 跨帧、跨视角只计一次 | `map` 平面 0.12 m 空间去重 | 已接入；漂移不超过 0.12 m 时合并 |
| 单帧误检不进入计数 | 空间近邻累计至少 3 帧才发布稳定目标 | 满足 |
| 未识别类别写空数组 | 组委会保存函数支持 | 尚未接入 |
| 自动生成 `<group_number>_answer.json` | 没有正式答案导出节点 | 不满足 |
| 必要时提交四个地图角点 | 没有 corners 配置与导出 | 尚未实现 |

### 评分答案的严格格式

答案顶层只能包含 `objects`，或者同时包含 `corners` 和 `objects`。`objects`
必须恰好包含裁判本轮发布的全部类别；缺失类别、额外类别、重复键都会使答案
无效。没有找到某类物体时必须保留该类别并写空数组：

```json
{
  "objects": {
    "apple": [],
    "coke_can": []
  }
}
```

每个物体只能包含有限数值类型的 `x`、`y`，不能增加 `z`、`frame_id`、
`stamp`、`confidence` 或 `count`。数量由每个类别数组的长度自动得到。

若本队 `/map` 与 Gazebo 世界坐标系未经过验证且不能确认重合，答案还必须
包含本队 `/map` 下人工标定的 `C_0`、`C_1`、`C_2`、`C_3`。评分器使用前三个
角点计算二维刚体变换，并用 `C_3` 验证。不得读取 world/SDF 的模型名称或位姿，
不得在程序中硬编码场景物体坐标。

答案必须由比赛程序在计时结束前自动生成，文件名严格为：

```text
<正整数组号>_answer.json
```

比赛结束后不得人工新建、补写、整理或重新生成答案。可以复用组委会
`scoring/generate_answer_example.py` 中的 `save_answer()` 进行格式校验和保存，
但传入的数据必须来自本队实际视觉、定位和跟踪结果。

### 达到可评分初版 Demo 的最小改动顺序

1. 验证当前 `map -> odom -> base_link` TF 和真实 YOLO 的 `map`
   `target_frame` 在比赛地图中保持稳定。
2. 在真实 YOLO 模式下同时启动 `object_counter`；输入消息的
   `header.frame_id` 必须为 `map`。
3. 验证计数器的多帧确认：目标需在 0.12 m 内累计至少 3 帧，且每帧置信度
   都大于等于 0.80；单帧和低置信度误检不得进入最终列表。
4. 发布一份包含已确认物体位置的稳定结果。只有 counts 不能生成评分答案。
5. 让目标类别接口接受组委会实际发布的类别列表。正式比赛是三个类别，
   `example.world` 接口测试只有 `apple` 和 `coke_can` 两个类别；测试代码不能
   把类别数量永久写死为三个。
6. 新增答案导出节点：接收组号、目标类别、稳定物体列表和可选 corners，在
   比赛结束前冻结结果并自动写入独立 `submissions/` 目录。
7. 使用组委会评分器检查 JSON 有效性、TP、FP、FN 和位置误差。评分匹配门限
   默认严格小于 `0.15 m`，工程目标应保持平面误差小于 `0.10 m` 留出余量。

example 场景的最终验收链路应为：

```text
启动导航/定位、相机和真实 YOLO
  -> 只收集 apple、coke_can
  -> 转换到 map 并多帧确认/空间去重
  -> 程序自动生成 submissions/<group_number>_answer.json
  -> score_submission.py 读取该文件进行评分
```

验收时重点检查：同一物体多次观察不产生重复答案、空场景不会留下记录、短暂
误检不会写入答案、目标移出视野后已确认位置仍保持稳定、所有坐标均为 `/map`
下的物体中心平面位置。只有该链路通过后，才可称为评分接口初版 Demo。

## 导航和建图是不是前置条件

不是所有视觉阶段都要等待导航和建图完成。

| 视觉工作 | 是否需要导航/建图 | 必需输入 |
|---|---|---|
| YOLO 数据准备和离线训练 | 不需要 | 物品模型、仿真 RGB 图像和类别标签 |
| ROS 2 单帧 2D 检测 | 不需要 | RGB 图像 |
| 相机坐标系 3D 定位 | 不需要 | RGB、depth、CameraInfo |
| 转换到 `base_link` | 不需要 | 正确的相机安装 TF |
| 转换到 `map` | 需要定位，不要求 Nav2 全部完成 | `map -> odom -> base_link` TF |
| 跨位置、跨视角去重计数 | 需要稳定地图定位 | `map` 和图像时间戳对应的 TF |
| 自动到客厅扫描 | 需要 | 地图、Nav2、客厅区域和扫描策略 |
| 餐桌抓取目标识别 | 导航到桌边后使用 | 深度、相机到 MoveIt frame 的 TF |

视觉组可以先独立推进相机、数据、YOLO 和相机坐标系 3D 定位。进入全局
去重前，导航/建图组应交付：

```text
/map
/odom
/tf
/tf_static
map -> odom -> base_link
living_room 和 table 命名区域
```

## 分阶段实施路线

每一阶段通过验收后再进入下一阶段，避免同时调模型、深度、TF、导航和机械臂。

### 阶段 0：确认比赛输入和类别

训练前确认：

1. 组委会提供的全部候选物品和标准英文类别名；
2. 每场比赛是否从候选集合中指定三个类别；
3. 是否需要区分具体品牌或外观相似的同类容器；
4. 是否提供物品 mesh、texture、预发 world 和正式 world；
5. 物品数量、摆放、姿态、光照和遮挡的随机范围；
6. 正式运行允许使用的话题，特别是是否禁止读取 Gazebo 物体真值状态。

模型标签、裁判输入、自定义消息和抓取配置必须使用同一套名称。例如：

```yaml
names:
  0: coke_can
  1: bowl
  2: windex_bottle
```

不要让检测器输出 `bottle`，而业务接口期待 `coke_can` 或
`windex_bottle`。

### 阶段 1：接入仿真 RGB-D 相机

最低可行方案是一台车体 RGB-D 相机：

```text
base_link/cover_link
  -> camera_link
     -> camera_color_optical_frame
     -> camera_depth_optical_frame
```

相机安装和配置要求：

- 能覆盖客厅物品和餐桌表面；
- 适当向下俯视，尽量避免机械臂遮挡主要视野；
- 明确分辨率、帧率、视场角和有效深度范围；
- 所有仿真与视觉节点统一使用 `use_sim_time:=true`。

基础话题至少应包含：

```text
/camera/color/image_raw
/camera/color/camera_info
/camera/depth/image_raw
/camera/depth/camera_info
```

如果驱动提供对齐到 RGB 的深度图，应优先使用类似：

```text
/camera/aligned_depth_to_color/image_raw
```

实际话题名必须以运行结果为准：

```bash
ros2 topic list | grep -E 'camera|image|depth|points'
ros2 topic hz /camera/color/image_raw
ros2 topic hz /camera/depth/image_raw
ros2 topic echo /camera/color/camera_info --once
ros2 run tf2_ros tf2_echo base_link camera_color_optical_frame
ros2 run rqt_image_view rqt_image_view
```

阶段验收：

- Gazebo 相机 sensor 已加载，而不只是 GUI 自由视角；
- ROS 2 持续收到 RGB、depth 和 CameraInfo；
- RGB 与深度方向、分辨率和视场一致或可正确配准；
- 相机 optical frame 能通过 TF 连到 `base_link`；
- 时间戳随 Gazebo 仿真时钟正确推进。

### 阶段 2：生成数据集并训练 YOLO 基线

通用 YOLO 权重可以作为初始化，但 `coke_can`、`windex_bottle` 等比赛专用类别
通常不属于通用数据集标签，因此应使用组委会物品模型进行微调。

数据应覆盖：

- 随机位置、朝向和同类物品数量；
- 近、中、远距离和不同观察角度；
- 不同光照、背景、桌面和墙面；
- 部分遮挡、密集摆放和运动模糊；
- 形状或颜色相似的干扰物；
- 完全没有目标的负样本。

初始每类建议至少准备 300～500 张有效图片，并加入约 20%～30% 的负样本。
后续根据误检和漏检情况扩充到每类 1000 个以上有效实例。

训练、验证和测试集应按 world、场景或随机种子拆分。不要把同一段视频的相邻
帧随机分到训练集和测试集，否则测试结果会虚高。

组委会提供的 Gazebo world 和模型已作为 ROS 2 包放在工作区：

```text
$HOME/husarion_rosbot_ws/src/wpr_simulation_ros2/
  worlds/                     # 例如 example.world、official.world
  models/                     # apple、bowl、coke_can、windex_bottle 等
```

该包的 `package.xml` 会导出包内的 `models/` 作为 Gazebo 模型路径，因此不要
再复制一份模型到本项目或工作区顶层。组委会后续提供的正式 world 应放入这个
包的 `worlds/`，并随包一起构建。

### YOLO 数据集的最终存放位置

第三方 YOLO 源码、数据集、训练权重、训练输出和 rosbag 统一放在工作区根目录下、
`src` 之外的以下路径：

```text
/home/david/husarion_rosbot_ws/perception_data/wpr_yolo/
  source/                          # 第三方 YOLO 算法源码，不放入 ROS src
    ultralytics/                   # 官方 ultralytics/ultralytics 仓库
  dataset/                         # YOLO 标注数据集
    images/{train,val,test}/
    labels/{train,val,test}/
    dataset.yaml
  weights/                         # 训练得到或下载的模型
    baseline.pt
    best.pt
  runs/                            # 每次训练的日志、曲线和评估结果
  rosbags/                         # RGB-D、CameraInfo、TF 离线回放数据
```

目录职责明确区分如下：

| 路径 | 只存放什么 |
|---|---|
| `$HOME/husarion_rosbot_ws/src/wpr_simulation_ros2/models/` | 组委会 Gazebo 物体、网格、纹理和 SDF 模型 |
| `$HOME/husarion_rosbot_ws/src/wpr_simulation_ros2/worlds/` | 组委会 Gazebo world 文件 |
| `$HOME/husarion_rosbot_ws/src/Vector_rosbot_control_project/vector_rosbot_perception/` | ROS 2 视觉代码、launch、轻量配置和单元测试 |
| `$HOME/husarion_rosbot_ws/perception_data/wpr_yolo/` | 第三方 YOLO 源码、数据集、权重、训练输出和 rosbag |

不要将第三方 YOLO 源码、数据集、YOLO 权重、TensorRT engine 或 rosbag 放进
`src/`，也不要提交到当前 Git 仓库。本文档只约定路径；首次采集或训练数据时
再手动创建 `perception_data/wpr_yolo/` 及其子目录。

团队通过 Git 同步 ROS 节点、训练配置和
`config/yolo_assets.yaml` 资产清单。`best.pt` 不直接进入普通 Git 历史；训练完成后
将其作为 GitHub Release 附件、Git LFS 对象或共享文件单独分发，并在资产清单中
填写 SHA-256、数据集版本和训练运行编号。其他成员将权重放到统一的
`perception_data/wpr_yolo/weights/best.pt` 后校验 SHA-256。

第一版优先使用 YOLO 检测模型快速跑通流程。如果矩形框混入过多桌面或背景
深度，导致 3D 定位不稳定，再升级为 YOLO 实例分割并从 mask 内提取深度。

模型验收不能只看 mAP，还要记录：

- 每类别 precision、recall 和混淆矩阵；
- 空场景平均误检数；
- 同类多实例漏检率；
- 近、中、远距离检测成功率；
- 单帧推理耗时、端到端延迟和实际 FPS。

比赛对 FP 和重复计数有惩罚，因此优先保证 precision，再通过多视角扫描提升
recall。

### 阶段 3：实现 ROS 2 YOLO 检测节点

第一版节点完成：

```text
sensor_msgs/Image
  -> cv_bridge/OpenCV
  -> YOLO inference
  -> 目标类别过滤
  -> 2D 检测结果
  -> 带框 debug image
```

建议接口：

```text
输入： /camera/color/image_raw
输出： /vector/perception/detections_2d
      /vector/perception/debug_image
```

2D 检测至少包含：

```text
class_name
confidence
xmin, ymin, xmax, ymax 或实例 mask
source image header/stamp
```

实现要求：

- 不要在图像订阅回调中直接执行慢推理；
- 回调只保存最新帧，推理 worker 处理最新数据，避免队列积压；
- 所有输出保留原始图像 header 和 stamp；
- 权重路径、设备、输入尺寸和阈值使用 ROS 参数；
- 模型加载失败、图像编码不支持时给出明确错误；
- 发布带框图像，便于判断是模型问题还是 3D/TF 问题。

### 阶段 4：RGB-D 同步与相机坐标系 3D 定位

使用 `message_filters` 同步 RGB、depth 和 CameraInfo。最终队列长度和时间容差
依据 Gazebo 实际时间戳调整。

每个检测的处理流程：

1. 获取检测框或实例 mask；
2. 在中心区域或 mask 内采集有效深度；
3. 删除 0、NaN、过近、过远和明显离群的深度；
4. 使用深度中位数或物体点云质心；
5. 使用 CameraInfo 内参反投影到相机光学坐标系；
6. 根据有效点云估计物体尺寸。

针孔模型：

```text
X = (u - cx) * Z / fx
Y = (v - cy) * Z / fy
Z = depth
```

`fx`、`fy`、`cx`、`cy` 来自 `sensor_msgs/CameraInfo`。深度图单位可能是
毫米或米，必须通过 encoding 和数值范围确认。

不要只读取检测框中心的单个深度像素。它可能是空洞、反光点或背景。矩形框方案
应使用中心区域和中位数；实例分割方案应先腐蚀 mask 边缘，再过滤离群点。

阶段验收：

- RViz/点云中目标点实际落在物体上；
- 无效深度不会产生零坐标、NaN 或异常远点；
- 在多个距离上测量相机坐标系定位误差；
- 同一静止物体的连续位置抖动可量化。

### 阶段 5：使用 TF2 转换到 `map`

使用图像采样时间的 TF，把目标从相机 optical frame 转换到 `map`：

```text
map -> odom -> base_link -> camera_link -> camera_*_optical_frame
```

转换后发布：

```text
/vector/perception/detections_3d
vector_rosbot_interfaces/msg/DetectedObjectArray
```

接口要求：

- `header.frame_id` 必须是 `map`；
- `header.stamp` 使用观测图像的采样时间；
- 数组中所有 pose 使用同一 frame 和 stamp；
- `tracking_id` 在一次扫描任务内保持稳定；
- 未估计朝向时，至少发布有效单位四元数；
- TF 不可用时有限等待或丢弃本帧，不要用最新 TF 替代历史 TF。

阶段验收：

- 机器人静止时，同一物体在 `map` 中的位置稳定；
- 机器人旋转或移动时，物体不会在地图中拖出一串重复点；
- 从不同角度观察同一物体，位置仍落在去重阈值内；
- 对照 Gazebo 离线真值测得目标中心误差小于 10 cm。

Gazebo 物体真值可用于离线标注和评测；除非规则明确允许，正式任务节点不要
直接读取物体名称或真值位姿来替代视觉识别。

### 阶段 6：多帧确认、跟踪和去重

当前 `object_counter` 按 tracking ID 或目标的平面近邻进行跨类别空间关联，并
要求同一轨迹累计至少 3 帧高置信度观测后才进入计数和 `stable_objects`。每帧
候选先按置信度降序处理，同一空间邻域的多个框只算最高候选的一次观测；跨帧
最终类别、位置和 Marker 始终保留历史最高置信度结果。

推荐状态机：

```text
TENTATIVE -> CONFIRMED -> LOST -> REMOVED
```

每条轨迹至少维护：

```text
tracking_id
class_name
position mean/covariance
size mean
confidence history
hit_count/miss_count
first_seen/last_seen
```

当前第一版使用“跨类别 + `map` 平面 0.12 m 最近邻”，累计 3 帧后确认为真实
目标，并用最高置信度观测解决双视角类别抖动。后续若需引入滑动时间窗、丢失
状态或更严格的连续帧语义，可再增加独立 tracker、2D IoU、尺寸、外观特征、
Hungarian 匹配或卡尔曼滤波。

必须测试：

- 同一个物体连续观察多帧只计一次；
- 暂时离开视野后重新出现不会重复计数；
- 两个相邻同类物体不会错误合并；
- 单帧误检不会进入最终结果；
- 类别短暂抖动不会生成两条确认轨迹；
- 机器人从不同位置观察时 tracking ID 保持稳定。

不要通过盲目增大 `deduplication_distance` 掩盖深度或 TF 问题，否则会把两个
相邻的真实物品合并。

### 阶段 7：实现 ScanAndCount action

项目已经定义 `vector_rosbot_interfaces/action/ScanAndCount`。真实 action server
应完成：

```text
接收 room_name、target_classes、maximum_duration
  -> 清空上一轮轨迹
  -> 等待相机和 TF 就绪
  -> 开始扫描和收集确认轨迹
  -> 判断扫描完成、取消或超时
  -> 冻结最终结果
  -> 返回 counts 和 objects
```

建议反馈阶段：

```text
INITIALIZING
WAITING_FOR_CAMERA
SCANNING
STABILIZING
FINALIZING
```

扫描结束后必须冻结结果，新图像不得继续改变本次 action 返回值。action server
还要处理 cancel、相机断流、TF 不可用和最大时长超时。

视觉节点不应直接向 `/cmd_vel` 发布速度。扫描旋转或多个扫描位姿由 task manager、
导航模块或专门的扫描控制器负责，视觉 action 只负责收集和反馈识别结果。

### 阶段 8：抓取目标选择与位姿

餐桌阶段从确认目标中选择置信度高、位置稳定、深度有效且机械臂可达的目标。
除中心位置外，抓取通常还需要：

- 物体尺寸；
- 桌面高度或平面；
- 遮挡和周围净空；
- 顶抓/侧抓模式；
- 物体朝向或类别相关的抓取偏移；
- 从 `map`/camera frame 到 MoveIt planning frame 的 TF。

与机械臂组提前约定：

```text
MoveIt planning frame
target_pose 表示物体中心还是夹爪抓取点
不同类别的夹爪开口和抓取偏移
允许的定位误差
桌面和相机架的碰撞体
```

视觉最终通过 `PickPlace.action` 提供 `tracking_id`、`class_name` 和带有效
`frame_id`/stamp 的 `PoseStamped`，不要传递没有 frame 的裸 xyz。

## 与现有接口的连接

真实视觉发布：

| 话题 | 类型 | 说明 |
|---|---|---|
| `/vector/perception/detections_3d` | `DetectedObjectArray` | `map` 下的确认目标 |
| `/vector/perception/counts` | `ObjectCountArray` | 三个指定类别的计数 |
| `/vector/perception/markers` | `MarkerArray` | RViz 位置和类别标签 |

已有服务：

| 服务 | 类型 | 说明 |
|---|---|---|
| `/vector/perception/set_targets` | `SetTaskTargets` | 设置三个英文类别 |
| `/vector/perception/reset` | `std_srvs/Trigger` | 清空当前轨迹与 Marker |

真实视觉的最小接入链路为：

```text
YOLO detector
  -> depth localizer
  -> TF to map
  -> confirmed tracker output
  -> existing object_counter
```

## 建议的软件拆分

新增代码时优先保持 ROS 节点薄、算法模块可脱离 ROS 单元测试：

```text
vector_rosbot_perception/
  vector_rosbot_perception/
    detector_node.py            # ROS 图像订阅和 YOLO 调用
    detector_backend.py         # 模型加载与纯推理逻辑
    depth_localizer_node.py     # RGB-D 同步和 3D 消息发布
    depth_utils.py              # 深度过滤和反投影
    tracker_node.py             # ROS tracker 接口
    track_manager.py            # 数据关联与轨迹状态机
    scan_and_count_server.py    # action server 与结果冻结
    grasp_target_selector.py    # 抓取候选评分与位姿输出
  config/
    detector.yaml
    tracking.yaml
    grasp_profiles.yaml
  test/
    test_depth_utils.py
    test_track_manager.py
    test_counting.py
```

这些是建议名称，不是现有文件；每次 PR 尽量只完成一个阶段。

## 测试和验收

### 单元测试

- 类别名称标准化；
- 深度单位和无效值过滤；
- 像素反投影；
- 三维距离与数据关联；
- 轨迹确认、丢失、恢复和删除；
- 重复轨迹合并；
- 结果冻结。

### rosbag 离线回放

建议记录：

```text
RGB
depth
CameraInfo
/tf
/tf_static
/odom
```

每次模型或算法改动后回放同一批 rosbag，比较检测结果、FP、最终计数、位置误差
和处理速度。

### Gazebo 集成测试

至少覆盖：

- 单目标、同类多目标和不同类别并排；
- 空场景和相似干扰物；
- 部分遮挡和重新出现；
- 机器人原地旋转和多观察位置；
- 两个物体间距接近去重阈值；
- 不同 world、光照和随机种子。

### 定位精度

用 Gazebo 真值做离线评测：

```text
error = sqrt((x-x_gt)^2 + (y-y_gt)^2 + (z-z_gt)^2)
```

记录平均误差、95% 分位误差和最大误差，不要只报告一次最优结果。项目阶段目标是
目标中心定位误差小于 10 cm，并优先减少 FP 和重复计数。

可使用仅限仿真验收的自动评测工具。运行前保持机器人和物体静止，并且只通过
`--model NAME:CLASS[:SURFACE_Z]` 列出当前相机视野内的模型；否则视野外模型会被
错误统计为 FN。`SURFACE_Z` 是模型局部坐标系中用于比较的可见顶部偏移：

```bash
source /opt/ros/humble/setup.bash
source /home/david/husarion_rosbot_ws/install/setup.bash

python3 /home/david/husarion_rosbot_ws/src/Vector_rosbot_control_project/\
vector_rosbot_perception/tools/evaluate_gazebo_perception.py \
  --model apple_clone_0:apple:0.072808 \
  --samples 10 --minimum-hits 3 \
  --output /tmp/perception_accuracy.json
```

若可乐罐也在当前视野，可增加：

```text
--model coke_can:coke_can:0.1264
```

报告包含 TP、FP、FN、每个匹配的平面/三维误差，以及误差的 mean、P95 和最大值。
工具会自动查找当前 Gazebo 的 `IGN_PARTITION`。它会读取 Gazebo 模型真值，因此
只能用于离线/仿真评测，禁止被正式识别、计数、评分答案或抓取节点调用。

## 推荐里程碑

1. Gazebo 机器人挂载 RGB-D 相机，ROS 2 能收到 RGB、depth、CameraInfo 和 TF。
2. YOLO 能对单张仿真图片输出正确英文类别和检测框。
3. ROS 2 实时发布 2D 检测和带框图像，且无明显帧积压。
4. 每个检测能获得稳定的相机坐标系 3D 位置。
5. 目标能用图像时间戳正确转换到 `map`，误差小于 10 cm。
6. 多帧和多视角观察同一物体只计数一次。
7. `ScanAndCount` 支持启动、反馈、取消、超时和最终冻结。
8. task manager 能调用扫描 action 获得三类计数。
9. 视觉目标能转换到 MoveIt planning frame 并支持仿真抓取。
10. 多个 world 和随机种子的完整流程回归稳定通过。

第一条主线应始终是：

```text
仿真相机 -> YOLO -> RGB-D 3D -> map TF -> 稳定去重计数
```

完成低 FP 的客厅计数后，再投入复杂的姿态估计和视觉抓取。

## 比赛权重的 RGB-D / TF 调试操作

这条链路使用当前训练完成的 18 类比赛权重
`perception_data/wpr_yolo/weights/best.pt`，同时验证检测、深度和 TF。权重不进入
普通 Git 历史，团队成员必须按 `config/yolo_assets.yaml` 校验 SHA-256。

1. 检查 Python 和 ROS 环境。团队约定 Ultralytics 环境位于
   `/home/david/.venvs/wpr_yolo`；运行前必须确认该环境内可执行
   `python3 -c 'from ultralytics import YOLO'`。本机若尚未配置该约定环境，使用
   已包含 Ultralytics 的环境后再 source ROS，不要把 Ultralytics 写入 ROS 的 apt
   依赖。

   ```bash
   source /opt/ros/humble/setup.bash
   source /home/david/husarion_rosbot_ws/install/setup.bash
   # 本机当前 Ultralytics 是 editable 安装，供 ros2 的 /usr/bin/python3 使用：
   export PYTHONPATH=/home/david/husarion_rosbot_ws/perception_data/wpr_yolo/source/ultralytics:/home/david/husarion_rosbot_ws/perception_data/wpr_yolo/.venv/lib/python3.10/site-packages:$PYTHONPATH
   ```

2. 在另一个终端启动已有的 Gazebo launch；本包不会启动 Gazebo 或训练。

3. 确认相机输入正在发布：

   ```bash
   ros2 topic list -t | grep -E 'overhead_camera|image|depth|camera_info'
   ros2 topic hz /overhead_camera/color/image_raw
   ros2 topic echo /overhead_camera/color/camera_info --once
   ```

4. 检查 RGB frame 和相机到车体的 TF。RGB `frame_id` 应为
   `overhead_camera_color_optical_frame`（以实际消息为准）：

   ```bash
   ros2 topic echo /overhead_camera/color/image_raw --once
   ros2 run tf2_ros tf2_echo base_link overhead_camera_color_optical_frame
   ```

5. 安装并启动深度配准。`depth_image_proc::RegisterNode` 会使用 depth 与 RGB
   两个 optical frame 间的 TF，所以它们不需要、也不应该被假设为同一 frame。
   本机若尚未安装该 ROS 包，手动执行下面命令后重新 source ROS：

   ```bash
   sudo apt install ros-humble-depth-image-proc
   ros2 launch vector_rosbot_perception depth_registration.launch.py
   ```

   可独立查看输出；RGB 和对齐深度必须具有相同分辨率：

   ```bash
   ros2 topic hz /overhead_camera/aligned_depth_to_color/image_raw
   ros2 run rqt_image_view rqt_image_view
   ```

6. 使用默认权重启动完整调试（默认同时启动配准）：

   ```bash
   ros2 launch vector_rosbot_perception yolo_tf_debug.launch.py
   ```

   在 Gazebo 放置 `apple`、`banana` 或 `bowl`，再查看带框图、三维消息和 Marker：

   ```bash
   ros2 topic hz /vector/perception/debug_image
   ros2 topic echo /vector/perception/detections_3d --once
   ros2 topic echo /vector/perception/debug_markers --once
   ```

   RViz 中添加 `MarkerArray`，话题选择 `/vector/perception/debug_markers`，Fixed
   Frame 选择 `base_link`。`detections_3d.header` 的 frame 和 stamp 与有效检测的
   pose 完全一致；没有深度或没有该时间点 TF 的框只出现在 debug image，不会发布
   假坐标。

   默认启用置信度、检测框几何尺寸、中心 ROI 有效深度、支撑环深度双峰、局部
   支撑面凸起量、桌面平面/凸包和真实坐标高度过滤。支撑环出现两个占比足够且
   间距超过阈值的深度层时标记为跨桌沿高风险候选，并提高后续凸包内缩要求；
   随后用相机姿态提供的重力方向约束 RANSAC 桌面拟合，候选必须高于桌面并投影
   在可见桌面凸包内部。无法建立可靠桌面平面的候选也会拒绝，不再把缺少支撑
   证据当作有效目标。

   ```yaml
   confidence_threshold: 0.80
   minimum_depth: 0.35
   maximum_depth: 1.80
   roi_scale: 0.50
   surface_filter_enabled: true
   minimum_surface_clearance: 0.02
   filter_relaxation_start_depth: 1.10
   filter_relaxation_full_depth: 1.50
   far_minimum_surface_clearance: 0.005
   far_table_plane_minimum_inlier_ratio: 0.30
   support_ring_scale: 1.35
   minimum_support_pixels: 50
   support_minimum_depth: 0.20
   support_maximum_depth: 3.00
   depth_bimodality_filter_enabled: true
   bimodality_ring_scale: 1.80
   bimodality_minimum_separation: 0.10
   bimodality_minimum_cluster_fraction: 0.20
   bimodality_hull_margin: 0.020
   table_plane_filter_enabled: true
   table_plane_ring_scale: 2.00
   table_plane_distance_threshold: 0.015
   table_plane_maximum_tilt_degrees: 20.0
   table_plane_minimum_inlier_ratio: 0.45
   minimum_height_above_table: 0.015
   maximum_height_above_table: 0.65
   table_hull_margin: 0.005
   geometry_filter_enabled: true
   maximum_box_area_ratio: 0.06
   maximum_box_width_ratio: 0.35
   maximum_box_height_ratio: 0.55
   object_height_filter_enabled: true
   minimum_object_height: 0.70
   maximum_object_height: 1.50
   occlusion_step_filter_enabled: true
   minimum_occlusion_step: 0.35
   ```

   `surface clearance` 低于门限时只记录风险，不再立即删除候选。启用
   `table_plane_filter_enabled` 后，候选会继续执行 TF、RANSAC 桌面拟合和凸包
   检查；平面高度及凸包有效时允许发布，只有桌面检查也失败时才最终拒绝。关闭
   桌面平面过滤时，旧的 surface 硬拒绝仍作为安全兜底生效。

   对距离相机较远的瓶装物体，固定门限容易因目标像素减少、深度噪声增大而产生
   FN。当前在深度不超过 1.10 m 时仍使用 clearance `0.02 m`、plane ratio
   `0.45` 的严格门限；在 1.10–1.50 m 之间线性放宽，1.50 m 及更远分别降至
   `0.005 m` 和 `0.30`。这只放宽两项易受距离影响的统计量；至少 50 个平面内点、
   重力方向/倾角、物体高于平面、凸包包含、深度双峰加强边距、遮挡深度台阶、
   绝对地图高度、检测框尺寸、0.80 置信度和 3 帧确认仍然生效。debug image 会在
   远距离通过项后标出 `far-pass(c=...,p=...)`，拒绝项则显示当帧实际采用的门限。

   支撑面和桌面拟合使用独立的 `support_minimum_depth`/`support_maximum_depth`
   窗口，不能复用检测窗口。深度双峰检查只分析检测框外的支撑环，因此真实物体
   与桌面的高度差不会被误判为双峰；桌沿两侧的近桌面和远背景则会形成两个显著
   深度簇。双峰候选不会仅凭双峰直接删除，而是把凸包内缩要求提高到 0.02 m；
   这样桌沿附近但确实受到桌面支撑的物体仍可保留，桌沿后方矩形则因落在凸包外
   被拒绝。调试图使用橙框显示 `depth-edge rejected` 或 `table rejected` 及具体
   深度间距、平面内点率、高度或凸包失败原因。

   **遮挡深度台阶（`occlusion_step_filter_enabled`）**：以上所有判据都是局部
   的——它们只能证明候选站在「某个高度和深度都合理」的水平面上，不能证明它站在
   **机器人面前那张桌子**上。当机器人以某些偏角扫描时，身后第二张桌子上的盒子会
   从面前桌子的远边上方露出来：它自己的邻域是一块干净、水平、高度 0.02–0.06 m、
   位于深度窗口内的桌面，于是距离窗口、双峰、凸包间距、RANSAC 平面、凸包投影和
   绝对高度过滤会**全部通过**，框中心落在两张桌子之间的空隙，看起来就像面前桌上
   的物体。真实桌面物体一定有「接触点正下方就是本张桌面（或它自己的底面）」这一
   性质；而远处桌上的盒子，其接触点下方若干行显示的是**更近**的本张桌面，是一个
   明显的深度台阶。该判据取检测框下方同宽区域深度的第 10 百分位与物体深度比较，
   台阶超过 `minimum_occlusion_step` 即拒绝，debug image 标注
   `occluded rejected; nearer surface ...`。真实物体即使紧贴远边，其下方也只有本
   张桌面（台阶 ≈ 0），因此不会误删；取第 10 百分位是为了避免桌沿后的少量背景
   像素把统计值抬高。

   另外两个同族、默认不接入节点的纯函数已实现并带单元测试，可在实机上验证后再
   启用：`nearest_support_plane_rejection_reason`（邻域内存在多个水平面时，强制
   对**离相机最近**的那个平面做验证，而不是让 RANSAC 选内点最多的平面）与
   `penetration_rejection_reason`（接触点射线与支撑面的交点深度应约等于传感器
   报告的深度，否则说明物体在支撑面之后）。

   高度窗口按 `example.world` 的桌面标定：桌面在 0.78 m，比赛物体只会出现在
   桌面上方，因此 `map` 高度低于 0.70 m 的候选（桌腿、桌腿之间的空隙、透过
   空隙看到的远背景和地面）直接丢弃。局部桌面上方高度上限放宽为 0.65 m，地图
   绝对高度上限同步放宽为 1.50 m，以保留约 3–4 个苹果高度的瓶装物体；两项上限
   必须成对调整，避免通过局部平面后又被绝对高度窗口删除。阈值是世界相关的：
   换正式 world 前用真值重新测量桌面高度，并把 `minimum_object_height` 设为桌面
   高度减去约 0.08 m 的安全余量。

7. `perception.launch.py` 保留旧 mock 演示。`use_mock:=true` 与
   `use_yolo:=true` 互斥，避免两个节点同时发布 `/vector/perception/detections_3d`；
   `use_yolo:=true` 时也不会启动只接受 `map` 数据的 object counter。

   ```bash
   ros2 launch vector_rosbot_perception perception.launch.py use_yolo:=true
   ```

8. 只有已经发布完整、时间正确的 `map -> odom -> base_link` TF 后，才能改为
   `target_frame:=map` 并接入 object counter。抓取时还必须转换到 MoveIt planning
   frame，不能把相机坐标直接交给机械臂。

## 最终权重切换

将训练产物单独分发到
`/home/david/husarion_rosbot_ws/perception_data/wpr_yolo/weights/best.pt` 后，只改
`config/yolo_tf_debug.yaml` 中的 `model_path`，或临时覆盖 launch 参数：

```bash
ros2 launch vector_rosbot_perception yolo_tf_debug.launch.py \
  model_path:=/home/david/husarion_rosbot_ws/perception_data/wpr_yolo/weights/best.pt
```

不需要修改 YOLO、深度定位或 TF Python 代码。请同时把 `target_classes` 改为最终
训练模型的实际英文类别名。

## 常见错误

- **没有相机话题**：先修复 Gazebo sensor 或 bridge；本节点不会生成相机数据。
- **没有 CameraInfo / RGB 与 depth 错位**：不能拿原始 depth 的同像素读 RGB 框；
  先启动 RegisterNode，并检查配准后的深度分辨率与 RGB 相同。
- **深度单位错误**：节点只接受 `16UC1`（毫米）或 `32FC1`（米）。其它 encoding
  会拒绝该框而不是猜测单位。
- **TF extrapolation 或连接失败**：确认 `base_link` 到 RGB optical frame 以及
  depth optical frame 的 TF 覆盖图像时间戳；节点不会用“最新 TF”冒充历史 TF。
- **找不到权重**：检查 YAML 的完整 `model_path` 和文件读取权限。
- **默认权重没有比赛物品**：这是预期情况；可用 COCO 的 apple、banana、bowl，或
  暂时使用手动检测框来调试深度/TF，但这不表示最终比赛精度合格。
- **ROS Python 找不到 ultralytics**：激活提供 Ultralytics 的虚拟环境后再运行
  `ros2 launch`；不要把它加入 package.xml 的 ROS apt 依赖。
- **cv_bridge 与 NumPy 冲突**：使用与 ROS Humble ABI 兼容的 NumPy；重装虚拟环境
  中 NumPy 前先验证 `python3 -c 'import cv_bridge, numpy'`。
