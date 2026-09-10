# ROSbot XL 底盘运动学与仿真参数自动调参报告

- 运行标识：`run_20260910_172220`
- 工作区：`/home/steno/husarion_rosbot_ws`
- 实验数据目录：`tuning_runs/run_20260910_172220/`
- 平台：Ubuntu 22.04 / ROS 2 Humble / Gazebo Fortress (Ignition Gazebo 6) / `ros_gz` / `ros2_control`
- 调参对象：ROSbot XL（`mecanum_drive_controller`）+ 放大后的 OpenMANIPULATOR-X 与上方相机支架，world 为 WPR `example.world`（`robocup_home`），地图 `example_map.yaml`
- 本文所有数值都来自本轮真实运行的 CSV/JSON，不是源码快照推断。凡未取得数据的项目，在§7 单列。

---

## 0. 结论摘要

1. **基线确实存在可复现的标定错误**：底盘实际行进速度是命令值的 1.064 倍（里程计因此低报 6.0%），原地旋转实际角速度在低角速度段是命令值的 1.218 倍（里程计高报 21.8%）。1 m 直行的里程计末端误差 6.0 cm，90° 转向的角度误差 19.5°，均超过本轮采用的工程目标。
2. **根因有两个，都已在数据上定位**：
   - 控制器几何与仿真物理几何不一致：URDF 麦轮碰撞半径是 **0.10 m**，控制器 `wheel_radius` 是 **0.094 m**；辨识出的有效滚动半径是 **0.10006 m**，与碰撞几何一致，说明这是控制器侧标定问题。
   - `wheel.urdf.xacro` 中麦轮接触 `slip1=0.035` 是一个极软的滚子轴向顺应系数（单位 m/N，法向力约 30 N 量级），使滚子轴向摩擦几乎失效，原地旋转相对理想麦轮运动学偏离 **2.9 倍**，并且**角速度响应在大约 0.2 rad/s 以上出现强非线性**（这是“误差随速度变化”的直接证据）。
3. **最优配置 C2**（见 §5.1）：把 `slip1` 改为 `0.0`（理想滚子：轴向不滑），再按辨识结果重新标定 `wheel_radius_multiplier=1.0638`、`wheel_separation_{x,y}_multiplier=0.8852`。旋转响应在整个测试范围（0.05–0.5 rad/s）内变成**线性**，一个几何标定值即可覆盖全量程。
   **随后按用户要求做了第二轮（C3，见 §10）：`wheel_radius_multiplier=1.0646`、`wheel_separation_{x,y}_multiplier=0.8866`**，把残余的里程计 yaw 尺度误差从 0.085% 再降到 0.041%（稳态）。**最终交付的乘数以 §10 为准。**
4. **验收结果**：直行里程计误差 **0.0004 mm/m**（目标 ≤50 mm/m），90° 转向里程计角度误差 **0.13°**（目标 ≤5°），线/角速度跟踪 **0.997–1.007**（目标 ±10%），静止漂移 **0.00 mm**，0.5 s 命令超时停车时延 0.64 s、残余位移 5.8 cm。全部通过。
5. **顺带核实并修复了一处厂商源码缺陷**：`mecanum_drive_controller.cpp::on_configure()` 把 x/y 轮距乘数写反。用不相等乘数做最小行为验证：修复前 `odom_wz/cmd_wz = 1.1160`（与预测比值 0.186/0.166 一致），修复后为 `0.9960`。乘数相等时该问题被掩盖。
6. **导航回归**：3/3 目标成功，AMCL 与真值误差 <1 cm，定位与路径跟踪正常。**已证实“导航角速度卡在 0.1 rad/s”来自 velocity_smoother**（实测 `max|cmd_vel_nav|=0.229` 被平滑为恰好 `0.100`）。把平滑器角速度上限提到 0.5 rad/s、角加速度对齐 RPP 的 0.6 rad/s² 后，交付角速度达到 0.500 rad/s，同 3 个目标耗时下降 **39%/65%/41%**，`Controller patience exceeded` 从首次运行的 **3 次**降到最终运行的 **0 次**；再把终点朝向容差从 0.2 rad 收紧到 0.05 rad，终点朝向残差从约 10.5° 降到 **1.1–2.0°**。
7. **未验证项**：Gazebo GPU 传感器渲染（LDR06 `gpu_lidar`、CAM02 相机）在本机不可用且会让 server 崩溃，本轮**没有**验证；真实视觉、动态障碍、抓取未涉及。

---

## 1. 运行环境、授权范围内的必要修复与运行目录

### 1.1 仓库归属（未做任何越界回滚）

工作区根**不是** Git 仓库；`src/.git` 是一个父仓库，同时 `src/rosbot_ros`、`src/husarion_controllers`、`src/vector_rosbot_control_project`、`src/open_manipulator_x`、`src/husarion_components_description` 各自是独立仓库。改动前逐一记录了 `rev-parse --show-toplevel`、`rev-parse HEAD`、`status --short`，完整记录见
`tuning_runs/run_20260910_172220/config_snapshot/baseline/GIT_STATE.txt`（含上游既有的 31/9/7/1 项未提交改动）。本轮只按文件粒度改动了本报告列出的文件，未执行 `git reset`/`git clean`/自动提交，未触碰无关的未提交修改。

### 1.2 环境阻塞与必要修复（都先取证再改）

| 现象 | 证据 | 处理 |
|---|---|---|
| 仿真启动后约 12 个 ROS 节点陆续 abort：`Failed to find a free participant index for domain 77` | 见 `logs/simulation.log`（第一次启动） | CycloneDDS 默认自动 participant index 只有 0..9。新增 `scripts/tuning/cyclonedds_tuning.xml`（`Domain/Discovery/MaxAutoParticipantIndex=500`），由 `session_env.sh` 通过 `CYCLONEDDS_URI` 导出。注意该键在 0.10.5 位于 `Discovery` 之下，放在 `Internal`/`General` 下会被报 `unknown element` 并直接创建 domain 失败（已逐项试过）。 |
| Gazebo server 在 spawn 后约 1 s 段错误（exit 139） | `Ogre2RenderEngine.cc:993 Unable to create the rendering window ... GLXWindow::create` → `:919 Failed to create dummy render window` → `Hashing/Hlms` 中 segfault | 见 §1.3 与 §7：本机 `nvidia-smi` 不可用、`/dev/nvidia0` 不存在（内核模块 595.84 已加载但未创建设备节点），而主 launch 无条件写入 `__GLX_VENDOR_LIBRARY_NAME=nvidia` 等变量，使 GLX/EGL 直接 `BadValue`。 |
| 主 launch 无条件强制 NVIDIA/PRIME/EGL | 对照实验：同一命令加这些变量时 `glxinfo` 报 `X Error: BadValue`；不加则 AMD/Mesa 正常 | 在 `rosbot_simulation.launch.py` 增加 `nvidia_prime` 参数（`auto`/`true`/`false`，默认 `auto`）：仅当 `/dev/nvidia0` 与 `/dev/nvidiactl` 存在时才注入这些变量。**保留了原有兼容措施**（驱动健康时行为不变），没有强制软件渲染。 |
| 去掉 NVIDIA 变量后 server 仍在创建 GPU 传感器渲染窗口时崩溃 | 无头与有头、有无 PRIME 变量均复现；`configuration:=basic`（去掉 LDR06/CAM02）可正常运行 | 崩在 `SensorsPrivate::RenderThread → RenderUtil::Init → Ogre2RenderEngine::InitAttempt`，触发点是机器人的 `gpu_lidar`/相机。新增 `scripts/tuning/prepare_world.py` 生成实验 world 副本，**只删除 `ignition-gazebo-sensors-system` 插件**，其余模型/位姿/碰撞/物理/插件完全保留，机器人 URDF 不动（质量、惯量、碰撞包络不变）。原始 world 在工作区外且未被修改。 |
| ROS 日志目录只读 | `Failed opening file /home/steno/.ros/log/...` | `session_env.sh` 把 `ROS_LOG_DIR` 指向本轮运行目录。 |
| `/tmp` 在同一次 `bash` 调用之外不存在 | 同一命令内创建的文件在下次调用中消失 | 运行目录改为工作区内 `tuning_runs/<run_id>/`，`session_env.sh` 中已注明原因。 |
| `ros2` CLI 可能连到旧 domain 的 daemon | — | `session_env.sh` 导出 `ROS2CLI_NO_DAEMON=1`。 |

### 1.3 进程编排

一次性把 Gazebo server 与 GUI 分离是原设计，本轮保留：server 用 `--headless-rendering -s -r`，GUI 延迟 2 s 独立启动。本轮进一步把 GUI 与 server 拆成两个受管进程，便于单独定位渲染问题。所有进程共用同一 `TUNING_GZ_PARTITION` 与 `ROS_DOMAIN_ID=77`、`ROS_LOCALHOST_ONLY=1`；实测 GUI、`ign service`、`ign topic` 都能看到同一 world。

启动/停止脚本为 `sim_up.sh` / `sim_down.sh`（后者只对本轮记录的 pid/pgid 发信号，绝不 `pkill -f ros`）。注意：本机 harness 的 shell 有自己的 PID namespace，`ps -o pgid= -p $$` 可能返回 0，脚本已加入“非正整数 pgid 一律丢弃并回退到 pid+子进程”的保护，避免 `kill -- -0` 误伤自身进程组（该问题在调试中真实触发过一次）。

### 1.4 结束时保留的展示会话（无任何运动命令，已做可视化验证）

调参结束后刻意保留了一个已验证存活的展示会话，便于直接观察最终配置：

| 保留内容 | 进程 | 关闭方式 |
|---|---|---|
| Gazebo server（C3 配置、60 Hz 扫描）+ 主链路（`wheel_odometry_tf`、`map_lidar`、bridge、`ros2_control`） | job `bash-41` | `job_kill bash-41`，或在本轮环境里执行 `bash scripts/tuning/sim_down.sh` |
| Gazebo GUI（独立进程，同一 partition） | job `bash-43` | `job_kill bash-43` |
| 独立 RViz（`lidar.rviz`，`use_sim_time`） | job `bash-42` | `job_kill bash-42` |

**GUI 这次是真正“看到了”而不只是“进程活着”**：新增 `scripts/tuning/capture_window.py`，用 `xwininfo` 定位窗口、`xwd -id` 抓取、并在进程内解析 XWD 头转成 PNG（本机没有 netpbm/ImageMagick，且 `xwd -root` 在 XWayland 下会 `BadMatch`，只有按窗口 id 抓才可用）：

- `screenshots/rviz_verified.png`：RViz 窗口（`0x1a00106`，标题为 `lidar.rviz - RViz`），显示 **Fixed Frame=odom、Global Status: Ok、RobotModel ✓、LaserScan(Status Ok, Topic /scan, Style Points)**、机器人模型与扫描点可见、31 fps。
- `screenshots/gazebo_gui.png`：Gazebo GUI 窗口（`0x220001a`，WM_CLASS `ign-gazebo-gui`），正确渲染 `robocup_home` 世界（墙体、桌、沙发等家具）与右侧 teleop 面板，底部显示实时率 **100.00%**。该面板本身就是一个 `/cmd_vel` 发布者（与 §2.1 记录的 `rosbot_gz_bridge` 对应），无人点击时保持静默——这也在截图里被直接证实。

**Gazebo GUI 的一个可复现的脆弱点（已定位，未修）**：由主 launch 的 `TimerAction` 启动的那个 GUI 进程在本次运行中于**启动阶段**崩在 Qt QML（`libQt5Qml.so.5` 的 `QQmlPropertyCache::~QQmlPropertyCache`，exit 139），与 §7 记录的 ogre2 传感器渲染崩溃不是同一个原因；按文档建议保留 server、**单独重启 GUI 即恢复正常**（`bash-43` 至今存活）。日志见 `logs/gz_gui_retry.log`；`libEGL warning: egl: failed to create dri2 screen` 与 dconf 只读告警仍在，但不影响显示。

结束时的安全状态已实测确认：

- `/cmd_vel` 剩余 publisher 为 `joy2twist` 与 `rosbot_gz_bridge`（GUI teleop），两者在 12 s 空闲窗口内**无任何消息**；`velocity_limiter` 与 Nav2 全部已停止，`ros2 action list` 中**没有**导航 action server，也没有活动目标。
- 向 `/cmd_vel` 连续发布零速后：四轮最大角速度 **2.2e-18 rad/s**，真值位姿 5 s 内漂移 **0.000 mm**。
- **没有**对不属于本轮的进程发过信号；未使用过 `pkill -f ros` / `killall gazebo`。

## 2. 审计结果

### 2.1 实际生效链路（运行时核实，不是只 grep YAML）

```text
测试程序 → /vector/cmd_vel_raw → velocity_limiter → /cmd_vel
        → mecanum_drive_controller/cmd_vel_unstamped（remap）→ 四轮 velocity
轮关节反馈 → /odometry/wheels → wheel_odometry_tf → odom→base_link TF
Gazebo 真值 → /gazebo/dynamic_pose → map_lidar → /scan
```

- `ros2 control list_controllers`：`mecanum_drive_controller` **active**，`differential_drive_controller` 不存在（未误用差速分支）。
- `ros2 param get` 逐项核对 `controllers.yaml`（`wheel_separation_x=0.34`、`y=0.54`、`wheel_radius=0.094`、multiplier 原值 0.39/0.39/1.00、`enable_odom_tf=False`、`cmd_vel_timeout=0.5`、`publish_rate=20`）——与 YAML 一致。`/mecanum_drive_controller` 的 `update_rate` 查出来是 0，因为该参数属于 `controller_manager` 而非控制器节点，属预期。
- `/cmd_vel` 有 3 个 publisher：`velocity_limiter`、`joy2twist`、`rosbot_gz_bridge`（GUI teleop）。空闲 12 s 内 `/cmd_vel` **无任何消息**，说明后两者静默；所有实验 CSV 中 `cmd_*` 与 `cmd_raw_*` 逐点相等，确认全程只有一路有效指令源。
- `/tf` 中 `odom→base_link` 只有一个来源（12 s 内 832 条 = 50 Hz 定时外推 + 20 Hz 精确采样），没有任何节点以 `odom` 为子帧（SIM 阶段无 `map→odom`，符合预期）。
- `/scan`：360 束、全部有效、`frame_id=laser`、范围 1.375–8.575 m，与文档描述一致。

### 2.2 Gazebo 真值参考原点核实

URDF 根链接是 `base_link`，`base_to_body_joint` 的 origin 为 `z=+wheel_radius`，即 **`base_link` 就在地面接触平面**。实测 `set_pose` 到 z=0.10 后自由落体稳定在 `z≈-6e-7`，与“模型原点 = `base_link`”一致，**不需要额外固定变换**。这很关键：本报告全部“真值”直接在 world 系下与 `base_link` 等价。

### 2.3 URDF→SDF 与物理后端

用真实 launch 的同一组 xacro 参数展开 URDF，再 `ign sdf -p` 转换（原始文件保留在 `urdf_sdf/`）：

- 物理后端是 world 里 `<plugin filename="ignition-gazebo-physics-system">`（DART），`<physics type="ignored">` 确实不是 ODE 声明。
- 轮子碰撞是 **cylinder radius=0.10**，`<surface><friction><ode>` 完整保留：`mu=0.8`、`mu2=0.2`、`slip1=0.035`、`slip2=0`、`fdir1` 按对角 ±45° 配置（`1 -1 0` / `1 1 0`）。`ignition:expressed_in` 属性在 SDF 中未声明命名空间，但轮子 link 与 `base_link` 只有平移无旋转，方向不受影响。
- 已确认 `ignition-physics-dartsim-plugin` 实现了 `FrictionPyramidPrimarySlipCompliance` / `SecondarySlipCompliance` 与 `fdir1`，即 **`slip1`/`slip2` 真正生效**（这是 §4.3 探针成立的前提）。
- 底盘仿真硬件插件是 `gz_ros2_control/GazeboSimSystem`，轮关节命令接口是 **velocity**（不是 PID 位置控制）；`position_proportional_gain=0.1` 只作用于位置接口。因此“命令跟踪误差”应按速度约束+接触求解理解，不能假设存在可调 PID。

---

## 3. 基线测量（改动前）

### 3.1 测试场地与安全包络

用 `map_clearance.py` 对地图做占用/间隙分析，并用 0.4 m 间隙的 BFS 确认连通性。测试起点选在 map `(-2.28, 4.06)`（world `(-3.28, 2.06)`）：**各方向自由距离均 ≥1.5 m**，可容纳 0.6 m 直行与 360° 原地旋转。静止 10 s 实测漂移 0.00 mm、z 波动 0.00 mm，说明该处既不穿模也不受挤压。

每次实验前用 `ign service /world/robocup_home/set_pose` 把机器人放回同一世界位姿，实验间用 SE(2) 对齐比较位移增量（不假设里程计从零开始）。

### 3.2 基线指标（`data/baseline` + `data/baseline_sweep`）

| 指标 | 基线实测 | 本轮工程目标 | 判定 |
|---|---:|---:|---|
| 静止 10 s 真值漂移 | 0.00 mm | ≤5 mm | 通过 |
| 直行线速度增益 `v_true/v_cmd`（0.03–0.25 m/s） | 1.060–1.072（均值 1.0638） | ±10% | 通过 |
| 里程计/真值 位移比 | 0.940 | — | 低报 6.0% |
| 1 m 直行里程计末端误差 | **6.00 cm/m** | ≤5 cm/m | **不通过** |
| 直行航向漂移 / 横向漂移 | 0.00006° / 0.00003 m | 单独报告 | 优秀 |
| 角速度增益 `w_true/w_cmd` | 0.05–0.16 rad/s：**1.215–1.218**；0.25：1.112；0.35：0.933；0.50：0.802 | ±10% | **不通过** |
| 90° 转向里程计角度误差 | **19.53°** | ≤5° | **不通过** |
| 命令超时（0.5 s）停车时延 / 残余位移 | 0.64 s / 5.8 cm | 报告 | — |

### 3.3 系统辨识（`identify_kinematics.py`）

模型：`v_true = A_v · M`（M 为四轮平均角速度），`w_true = A_w · S`（S = `-fl+fr-rl+rr`）。里程计与真值一致的条件是控制器几何等于物理几何：`R_cmd = A_v`、`L_cmd = A_v/(4·A_w)`。

| 量 | 基线辨识 | 含义 |
|---|---:|---|
| `A_v` | **0.100062 m**（6 个速度点极差 0.00051 m） | 有效滚动半径 = URDF 碰撞半径 0.10 m，而非控制器 0.094 m |
| 关节跟踪系数 n | **1.000000** | 轮关节精确复现命令（`v_cmd/R_c`），模型误差不在关节层 |
| `A_w`（≤0.16 rad/s） | **0.16654**（极差 0.0004） | 对应 `L_eff = 0.15033 m`，而控制器 `L_cmd = 0.1716 m` |
| 理想麦轮参考 | `A_v/(4×0.44) = 0.0569` | 实测是理想的 **2.93 倍** → 滚子轴向摩擦几乎失效 |

### 3.4 关键发现：角速度误差随角速度强非线性

细分扫描（`data/baseline_sweep`，每点 10 s）：

| `w_cmd` (rad/s) | 0.05 | 0.08 | 0.12 | 0.16 | 0.25 | 0.35 | 0.50 |
|---|---:|---:|---:|---:|---:|---:|---:|
| 增益 `w_true/w_cmd` | 1.215 | 1.218 | 1.216 | 1.216 | 1.112 | 0.933 | 0.802 |
| `A_w` | 0.1665 | 0.1667 | 0.1665 | 0.1665 | 0.1523 | 0.1278 | 0.1097 |

线速度侧在 0.03–0.25 m/s 完全线性（`A_v` 极差 0.17%），角速度侧在 0.16 rad/s 以下有干净平台、之后单调下降。按任务要求“误差随速度明显变化时先查物理模型”，而不是直接把两段混进一个拟合值——因此先做了 §4.3 的物理探针。

---

## 4. 候选迭代

每轮只改一组有明确耦合关系的参数；每次改动都写入 `config_snapshot/changes.json`（含文件、完整路径、旧值、新值、理由）。

### 4.1 候选 C1：纯运动学标定（不改物理模型）

- `wheel_radius_multiplier: 1.00 → 1.0645`（= `A_v/0.094`）
- `wheel_separation_x/y_multiplier: 0.39 → 0.3417`（= `L_eff/0.44`，x/y 保持相等，因平面运动无法独立辨识两个间距）

结果（`data/C1_sep_rad` + `data/C1_sweep`）：

| 指标 | 基线 | C1 |
|---|---:|---:|
| 1 m 直行里程计误差 | 6.00 cm/m | **0.0006 cm/m** |
| 90° 转向里程计角度误差 | 19.53° | **0.127°** |
| 线速度增益范围 | 1.060–1.069 | 0.997–1.008 |
| 角速度增益范围 | 0.879–1.218 | 0.998–1.002（≤0.25 rad/s）/ 0.793（0.4 rad/s） |

结论：低速段（≤0.25 rad/s，恰是导航实际使用区间）已经几乎完美，但 0.4/0.5 rad/s 反而比基线更差（0.793/0.714），因为标定把命令模式放大了。这**不能**接受为最终值，除非确认使用范围——所以继续查物理模型。

### 4.2 源码不一致核实（任务 §5.1 明确要求）

`mecanum_drive_controller.cpp` 中 `update()` 用 `x_mult·sep_x`、`y_mult·sep_y` 计算轮速；而 `on_configure()` 给里程计设几何时用了 `y_mult·sep_x`、`x_mult·sep_y`（互换）。当两乘数相等时两者数值相同，被完全掩盖。

用不相等乘数做**最小行为验证**（`data/P1_slip0_unequal`，`m_x=0.30, m_y=0.50`，纯 `wz=0.1`）：

| | `odom_wz` | `cmd_wz` | 比值 | 预测 |
|---|---:|---:|---:|---|
| 修复前 | 0.111377 | 0.099800 | **1.1160** | `L_cmd/L_odom = 0.186/0.166 = 1.1205` |
| 修复后 | 0.099401 | 0.099800 | **0.9960** | 1.0（残差是 20 Hz 里程计采样与 50 Hz 记录的对齐误差） |

已按“单独可解释的代码变更”修复该两行（新增注释说明），`colcon build --packages-select mecanum_drive_controller` 重建并用上表复验；物理真值 `w_true` 在修复前后完全一致，证明修复只影响里程计模型、不影响被控对象。

### 4.3 物理模型探针：`slip1`（假设 → 单变量实验）

假设：`slip1=0.035`（m/N）对约 30 N 法向力而言极软，使滚子轴向摩擦近似失效；这既解释了“实测旋转是理想麦轮的 2.93 倍”，也解释了高速段的非线性（速度越高、需要越大的轴向力，越先进入滑移饱和）。

实验：仅把 `wheel.urdf.xacro` 两处 `slip1: 0.035 → 0.0`（理想滚子：轴向不滑），其他不变，重启仿真，测 `wz = 0.1/0.25/0.5`（`data/P1_slip0_unequal`）：

| `wz` (rad/s) | 0.10 | 0.25 | 0.50 |
|---|---:|---:|---:|
| `A_w`（slip1=0.035） | 0.1665 | 0.1523 | 0.1097 |
| `A_w`（slip1=0.0） | 0.06420 | 0.06416 | 0.06419 |

- `slip1=0` 时 `A_w` 跨全量程恒定（极差 0.000039，**线性**），且 `A_w=0.06418` 只比理想麦轮 0.0569 高 12.8%，而 `slip1=0.035` 时高 193%。
- 平移不受影响（驱动方向是次级方向，`mu2`/`slip2` 未变）：`A_v=0.099996`，与基线一致。
- 静止/停车指标无退化（静止漂移 0，`vx=0.1` 停车位移 1.2 cm）。

结论：假设成立。`slip1=0` 使仿真行为回到控制器逆运动学所依据的标准理想麦轮假设，并且是**唯一让单组几何参数在全量程成立**的选择。

### 4.4 最优配置 C2：物理模型修正 + 重新标定

- `slip1: 0.035 → 0.0`
- `wheel_radius_multiplier: 1.0638`（= `A_v/0.094`，`A_v=0.099996`）
- `wheel_separation_{x,y}_multiplier: 0.8852`（= `L_eff/0.44`，`L_eff=0.38949 m`）

自洽性核对：`R_cmd = 0.099997` vs `A_v = 0.099996`（比 1.00001）；`L_cmd = 0.389488` vs `A_v/(4A_w) = 0.389490`（比 1.00000）。乘数 0.8852 只比几何值 1.0 低 11.5%，是滚子挤压/有限接触斑带来的合理残差，未出现“为了消误差而远离几何”的情况。

---

## 5. 最优配置与验收

### 5.1 参数变更清单

| 文件 | 完整 YAML/Xacro 路径 | 旧值 | 新值 | 单位 | 理由 | 生效验证 |
|---|---|---:|---:|---|---|---|
| `src/rosbot_ros/rosbot_controller/config/rosbot_xl/controllers.yaml` | `/**/mecanum_drive_controller/ros__parameters/wheel_radius_multiplier` | 1.00 → 1.0638 (C2) | **1.0646 (C3)** | — | 辨识有效滚动半径 0.100071 m vs 控制器 0.094 m；使里程计=真值 | 重启后 `ros2 param get` = 1.0646；`odom_scale_translation=0.99996` |
| 同上 | `.../wheel_separation_x_multiplier` | 0.39 → 0.8852 (C2) | **0.8866 (C3)** | — | 辨识 `L_eff=0.390108 m`（`A_w=0.064130`）vs 几何 0.44 m | `ros2 param get` = 0.8866；稳态 yaw 尺度误差 0.041% |
| 同上 | `.../wheel_separation_y_multiplier` | 0.39 → 0.8852 (C2) | **0.8866 (C3)** | — | x/y 在平面运动中不可独立辨识，保持相等 | 同上 |
| `src/rosbot_ros/rosbot_description/urdf/rosbot_xl/wheel.urdf.xacro` | 麦轮 `<gazebo>/<collision>/<surface>/<friction>/<ode>/<slip1>`（两处，麦轮/普通轮块） | 0.035 | **0.0** | m/N | 消除滚子轴向过软顺应；使响应线性且贴近理想麦轮 | 重启后 `odom_scale_rotation` 全量程 1.0018；`A_w` 极差 0.000039 |
| `src/husarion_controllers/mecanum_drive_controller/src/mecanum_drive_controller.cpp` | `on_configure()` 中 `odometry_.setWheelParams(...)` 前的两行 | `y_mult·sep_x`, `x_mult·sep_y` | **`x_mult·sep_x`, `y_mult·sep_y`** | — | 与 `update()` 一致；乘数不等时里程计角速度错误（实测 1.1160） | 重建 + 不等乘数最小行为验证：1.1160 → 0.9960 |
| `src/vector_rosbot_control_project/vector_rosbot_simulation/launch/rosbot_simulation.launch.py` | 新增 launch 参数 `nvidia_prime`（`auto/true/false`，默认 `auto`） | 无条件注入 NVIDIA/PRIME/EGL | 仅在 `/dev/nvidia0`+`/dev/nvidiactl` 存在时注入 | — | 本机 NVIDIA 设备节点缺失时强制该变量会让 GLX/EGL 失败并导致 server 段错误 | 启动日志打印 `NVIDIA/PRIME/EGL offload environment NOT applied`；server 存活 |
| `src/vector_rosbot_control_project/vector_rosbot_navigation/config/nav2_params.yaml` | `velocity_smoother/ros__parameters/max_velocity[2]`（及 `min_velocity[2]`） | 0.1 / -0.1 | **0.5 / -0.5** | rad/s | 实测 `max\|cmd_vel_nav\|=0.229` 被卡到 0.100，是转向慢的主因 | 重启后实测 `max\|cmd_vel\|=0.500`，同目标耗时 −39%~−65%；`patience exceeded` 首次运行 3 次、最终运行 0 次 |
| 同上 | `.../max_accel[2]`、`max_decel[2]` | 0.2 / -0.2 | **0.6 / -0.6** | rad/s² | 与 RPP `max_angular_accel=0.6` 对齐；外层 limiter 仍限 0.6 rad/s | 同上 |
| 同上 | `controller_server/ros__parameters/general_goal_checker/yaw_goal_tolerance` | 0.2 | **0.05** | rad | 底盘已能精确跟踪角速度，原 0.2 rad 使所有目标都停在约 10° 残差处 | `ros2 param get` = 0.05；终点朝向残差 10.5° → **1.1–2.0°** |

| `src/vector_rosbot_control_project/vector_rosbot_simulation/launch/rosbot_simulation.launch.py` | `lidar_rate` 默认值 | 30.0 | **60.0** | Hz | 导航原地转向的定位 yaw 误差按 `wz/f_scan` 量化（0.5 rad/s ÷ 30 Hz = 0.96°/帧）；真值流本身有 ~59 Hz 可用 | 实测 `/scan` 29.99 → **58.74 Hz**；180° 原地转向 AMCL yaw 误差 rms −22%、峰值 −22%；RTF 0.915 → 0.917（无代价） |
| 同上 | `odom_tf_rate` 默认值 | 50.0 | **100.0** | Hz | 保持“odom TF 频率 ≥ lidar_rate”的既有约定 | 实测 `odom→base_link` TF 69 → **119.9 Hz** |

未改动：`base_control.yaml`（limiter `x=0.25 / y=0 / yaw=0.6`、`timeout=0.5`）、Nav2 controller/planner/costmap、AMCL 噪声、`map_lidar`、`wheel_odometry_tf`、机械臂与感知配置。`y` 方向仍被 limiter 禁止（横移不是当前导航基线）。

### 5.2 验收对比（同一起点、同一指令矩阵）

| 指标 | 基线 | C1（仅运动学） | **C2（最优）** | 目标 |
|---|---:|---:|---:|---:|
| 静止 10 s 漂移 | 0.00 mm | 0.00 mm | **0.00 mm** | ≤5 mm |
| 直行里程计误差 / m | 6.00 cm | 0.0006 cm | **0.00004 cm** | ≤5 cm |
| 90° 转向里程计角度误差 | 19.53° | 0.127° | **0.127°** | ≤5° |
| 线速度增益范围 | 1.060–1.069 | 0.997–1.008 | **0.997–1.007** | ±10% |
| 角速度增益范围 | 0.879–1.218 | 0.793–1.002 | **0.998–0.999** | ±10% |
| 里程计/真值 平移比 | 0.940 | 1.0006 | **0.99996** | — |
| 里程计/真值 旋转比 | 0.822–1.273 | 0.82–1.26 | **1.0018** | — |
| 直行航向漂移 | 0.00006° | 0.00006° | **0.00000°** | 单列 |
| 直行横向漂移 | 0.00003 m | 0.00003 m | **0.00000 m** | 单列 |
| 旋转中心平移（最大） | 0.041 m | 0.047 m | **0.0028 m** | 单列 |
| 弧线（vx=wz=0.1）增益 | — | — | **vx 0.9994 / wz 0.9981**，末端误差 1.5 mm | ±10% |
| 停车时延 / 残余位移 | 0.32 s / 4.1 cm | 0.64 s / 5.7 cm | **0.64 s / 5.8 cm** | 报告 |
| 静态漂移 / z 波动 | 0 / 0 | 0 / 0 | **0 / 0** | 无持续抖动/侧翻 |

C2 各代表点原始数据（`data/C2_final`）：

| 实验 | 命令 | 真值 | 增益 | 真值位移 | 里程计位移 | 末端误差 | 真值转角 | 里程计转角 | 角度误差 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `fwd_010` | 0.100 m/s | 0.100 | 1.002 | 0.6050 m | 0.6050 m | 0.0 mm | — | — | — |
| `fwd_005` | 0.050 | 0.050 | 1.000 | 0.6025 | 0.6025 | 0.0 mm | — | — | — |
| `fwd_020` | 0.200 | 0.201 | 1.004 | 0.6100 | 0.6100 | 0.0 mm | — | — | — |
| `ccw_010`（90°） | 0.100 rad/s | 0.100 | 0.998 | — | — | 0.0 mm | 1.573 | 1.575 | **0.11°** |
| `ccw_020`（180°） | 0.200 | 0.200 | 0.999 | — | — | 0.3 mm | 3.143 | 3.148 | **0.29°** |
| `ccw_040`（360°） | 0.400 | 0.399 | 0.998 | — | — | 1.6 mm | 6.287 | 6.300 | **0.74°** |
| `unseen_wz_050` | 0.500 | 0.499 | 0.998 | — | — | 2.8 mm | 5.010 | 5.025 | **0.86°** |
| `timeout_stop` | 0.100（3 s 后停发） | 0.100 | 0.997 | 0.3500 | 0.3500 | 0.2 mm | — | — | — |

### 5.3 重复性与未参与搜索的条件

- 同一条件重复 3 次（`repeat_fwd_010_a/b/c`）：真值与里程计位移**每次都等于 0.6050 m**，末段误差 0.0 mm。
- 同一 90° 转向重复 3 次（`repeat_turn90_a/b/c`）：角度误差均为 **0.002 rad（0.11°）**。
- 另有 3 个在辨识中**未使用**的速度/角速度（`unseen_vx_012`、`unseen_wz_007`、`unseen_wz_030`）以及 `unseen_wz_050`，全部落在同一精度内，说明标定不是对搜索点的过拟合。
- 随机性说明：Gazebo 物理在本机是确定性的（相同种子/初始位姿下重复结果逐位相同），因此“重复 3 次”的离散度是 0；这**不**代表真机可重复性。

### 5.4 闭环（矩形）测试

先设计的一版矩形把第 3/4 条边写成倒车，路径几何本身不闭合，属于**实验设计错误**；该轮数据（`data/C2_final/rect_*`）保留但在聚合中显式排除。重新设计的 `data/C2_rect`（4 条 0.30 m 前进边 + 4 次 90° 右转，全程不传送）：

| 量 | 实测 |
|---|---:|
| 起点/终点真值位姿差 | **0.53 cm / +1.40°** |
| 里程计闭合差（自身） | 0.80 cm |
| 真值 vs 里程计闭合差 | ≈0.3 cm |

作为对照（**外推，不是实测**）：用基线实测的单段误差（每 90° 高报 19.5°、平移低报 6.0%）推算同样 1.2 m 矩形，会闭合在约 7 cm 与约 78° 的偏差上。基线未重跑该闭环，故仅作量级参考。

---

## 6. 导航回归与导航参数协调

导航阶段按文档要求：停掉底盘阶段的 BASE limiter，由 `navigation.launch.py` 只启一份 limiter；AMCL/`map→odom` 只有这一个来源；`rviz:=false`（已有独立 RViz 进程）。

- 运行时核实 `ros2 param get /controller_server odom_topic` = **`/odometry/wheels`**（`RewrittenYaml` 生效，未误用 `/odometry/filtered`）。
- lifecycle：`amcl / controller_server / planner_server / behavior_server / bt_navigator / smoother_server / velocity_smoother / map_server` 全部 **active**。
- 3 个目标（都在 2.4–3.9 m、含“目标在身后”和转向）：**3/3 成功**。

| 目标 | 位置误差 | 朝向误差（最终） | AMCL−真值 | 耗时（原平滑器 0.1 rad/s） | 耗时（平滑器 0.5 rad/s + 容差 0.05 rad） |
|---|---:|---:|---:|---:|---:|
| `nav_g1_forward` | 0.094 m | **+1.1°** | 0.44 cm | 82.2 s | **50.1 s** |
| `nav_g2_far_west` | 0.095 m | **+1.3°** | 0.80 cm | 53.3 s | **18.5 s** |
| `nav_g3_behind_right` | 0.090 m | **−2.0°** | 0.37 cm | 63.4 s | **37.3 s** |

（位置目标容差 0.15 m；朝向容差由 0.2 rad 收紧到 0.05 rad。中间一轮“仅放开角速度、容差仍为 0.2 rad”的朝向残差是 9.2°/9.2°/−10.2°，正好卡在旧容差边缘——这直接证明残差来自容差而非底盘能力。三次运行的原始 CSV 分别在 `data/nav_C2/`、`data/nav_C2_raised/`、`data/nav_C2_tight/`。）

关键证据与协调结论：

- 命令链实测：`max|cmd_vel_nav| = 0.229 rad/s`，经过 velocity_smoother 后**恰好变成 0.100 rad/s**，limiter 的 0.6 rad/s 上限从未触发。**“导航角速度卡在 0.1 rad/s”的主因就是 smoother 的 `max_velocity[2]=0.1`**，不是底盘能力、不是 limiter。
- 把 smoother 角速度上限提到 0.5 rad/s、角加速度对齐 RPP 的 0.6 rad/s² 后，交付角速度实测达到 **0.500 rad/s**，同 3 个目标耗时下降 **39% / 65% / 41%**，成功率不变。
- 收紧 `yaw_goal_tolerance` 到 0.05 rad 后终点朝向残差为 **1.1° / 1.3° / −2.0°**（收紧前 9.2° / 9.2° / −10.2°），位置误差基本不变（≤9.5 cm，容差 15 cm）。收紧容差是“不放宽验收标准”的方向，且前提是底盘已经能准确跟踪角速度（§5.2）。
- 原平滑器配置下出现 3 次 `Controller patience exceeded`（progress checker 0.05 m / 30 s）；**最终**那次运行该项为 **0 次**，说明恢复行为不是底盘跟踪不足引起的。中间一轮的 `logs/navigation.log` 因每次重启都被截断，未留计数，故这里只声明有据可查的两次。
- 需要说明：AMCL 误差 <1 cm 属于理想化基线——`/scan` 由 `map_lidar` 在与 AMCL 相同的地图上 raycast 合成，因此它验证的是“里程计+TF+导航链路自洽”，**不能**代表真实激光定位精度（§7）。

---

## 7. 失败实验、未验证项与测量盲区

**失败/作废实验（数据保留，不计入结论）**

1. 第一版矩形闭环实验设计错误（第 3/4 边应为前进却写成倒车），导致路径不闭合、末两段出现 0.176 m 横向偏差与 0.63 的角速度增益。已在 `compare_rounds.py --exclude rect_` 中排除，并用 `data/C2_rect` 重做。
2. 首次仿真启动因 CycloneDDS participant index 耗尽与 NVIDIA/EGL 强制变量两次整体失败；原始日志保留在 `logs/simulation.log`（已被后续覆盖）与 `logs/gsrv_nv.log`、`logs/gsrv_nongpu.log` 对照记录，结论见 §1.2。
3. 用 `<slip1>` 探针与“不等乘数”探针时的参数属于**实验态**，`changes.json` 中有完整记录；最终已回到 C2 的等乘数配置。

**未验证 / 受限（不能算作已通过）**

1. **Gazebo GPU 传感器渲染未验证**：本轮实验 world 移除了 `Sensors` 插件（原因见 §1.2）。因此 LDR06 `gpu_lidar`、CAM02（color/depth）相机、仿真 IMU 的**渲染/数据通路没有验证**；`/scan_gazebo` 无数据。`/scan` 仍来自 `map_lidar` 的离线地图 raycast，只反映静态地图障碍，**不能**据此宣称真实激光性能、未知障碍避障或重新建图能力。
2. **Gazebo GUI（部分验证）**：已抓到窗口截图并确认正确渲染 world 与 teleop 面板（见 §1.4），但**没有做人工交互**（本轮无键盘/鼠标输入，未验证 teleop 按钮是否真的能驱动底盘）；主 launch 延迟启动的那个 GUI 进程会在启动阶段崩在 Qt QML，需要单独重启（已定位、未修，属 GUI 层缺陷而非调参问题）。`dconf` 只读告警与 `libEGL warning: egl: failed to create dri2 screen` 仍在。
3. **RViz**：已抓到窗口截图，确认 Fixed Frame=odom、Global Status Ok、RobotModel 与 LaserScan 均 Ok、扫描点与机器人模型可见（见 §1.4）。仍**未验证**的是：交互式工具、导航阶段的 `navigation.rviz` 配置显示、以及 RViz 长时间运行下的稳定性（本轮 RViz 跨越 7 次仿真重启、每次仿真时间回跳都正常自恢复，最终正常退出而非崩溃）。
4. **碰撞观测方式**：本机模型没有 contact 传感器，因此“零碰撞”结论依据是(a) 地图几何间隙预检（起点各向 ≥1.5 m）、(b) 静止 10 s 漂移 0.00 mm、(c) 直行航向/横向漂移 0.000°/0.000 m、(d) 旋转中心平移 ≤2.8 mm。盲区是：无法直接给出接触力或最小距离，也没有视频证据。
5. **动态障碍、真实视觉、抓取、比赛状态机**：完全未涉及。`competition.launch.py` 的已知问题（`living_room_scan` 区域不存在、`verified=false`、`start` 区域不在 spawn 位姿等）本轮未修改、未验证。
6. **横移（vy）**：limiter 仍为 `max_linear_y=0.0`，未做麦轮横移实验；不能宣称全向导航已支持。
7. **URDF 中 controller 0.094 与 collision 0.10 的“笔误”问题**：本轮把控制器侧作为标定值处理（`1.0638×0.094 = 0.1000`），并**没有**改 URDF 半径。若后续把 URDF 改为 0.094，则必须重新标定，且会改变整机接触高度，属于另一轮任务。

---

## 8. 复现、构建与回滚

### 8.1 复现一次完整测量

```bash
cd /home/steno/husarion_rosbot_ws
source src/vector_rosbot_control_project/scripts/tuning/session_env.sh

bash src/vector_rosbot_control_project/scripts/tuning/sim_up.sh \
     gz_headless_mode:=false rviz:=false        # 受管后台进程
bash src/vector_rosbot_control_project/scripts/tuning/wait_ready.sh
ros2 launch vector_rosbot_base_control base_control.launch.py use_sim_time:=true
bash src/vector_rosbot_control_project/scripts/tuning/run_candidate.sh <label> \
     --start-pose=-2.28,4.06,0 \
     --plan src/vector_rosbot_control_project/scripts/tuning/plan_final.json
python3 src/vector_rosbot_control_project/scripts/tuning/identify_kinematics.py \
     tuning_runs/<run_id>/data/<label>
python3 src/vector_rosbot_control_project/scripts/tuning/compare_rounds.py \
     baseline=tuning_runs/<run_id>/data/baseline \
     C2=tuning_runs/<run_id>/data/<label> --exclude rect_ --closed-loop-prefix rect2_
```

导航阶段：先停 BASE limiter，再 `bash scripts/tuning/nav_up.sh --teleport-initial`（会先把机器人放到 AMCL 初始位姿 map(-3.0,1.5)），然后
`python3 scripts/tuning/nav_regression.py --out-dir <dir> --goals scripts/tuning/nav_goals.json`。

### 8.2 构建

改动 C++（`mecanum_drive_controller`）后：

```bash
source /opt/ros/humble/setup.bash
source /home/steno/wpr_ros2_ws/install/setup.bash
colcon build --symlink-install --packages-select mecanum_drive_controller \
  --event-handlers console_cohesion+
```

`controllers.yaml`、`nav2_params.yaml`、`.urdf.xacro` 都是 `--symlink-install` 的符号链接（已 `readlink -f` 核实指向源码），只需重启相应进程；**已运行的系统不会因为改盘上文件而改变**，所有生效验证都在重启后用 `ros2 param get` / 实测数据完成。

### 8.3 回滚

```bash
bash src/vector_rosbot_control_project/scripts/tuning/rollback.sh baseline            # 预览
bash src/vector_rosbot_control_project/scripts/tuning/rollback.sh baseline --dry-run  # 只看会改什么
```

`rollback.sh` 按 `config_snapshot/baseline/HASHES.txt` 逐文件还原**只属于本轮**的文件（`controllers.yaml`、`wheel.urdf.xacro`），因此不会像 `git checkout -- .` 那样丢掉团队原有的未提交修改。脚本最后会提示：C++ 源码修复与 launch 的 `nvidia_prime` 参数**不会**自动回退（属缺陷修复而非调参值），并给出显式回退命令。`nav2_params.yaml` 的两处导航改动用同样方式回滚（快照 `nav2_params_before_limiter.yaml` 就在运行目录内）。

---

## 9. 剩余限制与下一步建议（有证据支撑）

1. **转向高速段已不成问题，但物理模型是拟合本仿真器**：C2 的线性来自 `slip1=0`。若之后修改轮子碰撞形状（例如真正建出滚子几何）或更换接触参数，必须重跑 §4.3 的探针与 §3.3 的辨识，不能沿用 0.8852。
2. **导航层可继续优化**：终点朝向残差已由 0.05 rad 容差 + 放开角速度降到 1–2°，位置残差约 9.4 cm（容差 15 cm），主要来自 RPP 的 `desired_linear_vel=0.2`、`lookahead_dist=0.6` 与 goal checker 的交互；`progress_checker` 的 0.05 m/30 s 目前不再触发，但恢复行为本身未做压力测试。这些都不应通过放宽容差实现。
3. **AMCL 与 costmap**：本轮 AMCL−真值误差 <1 cm，是因为 `/scan` 由同一张地图 raycast 合成，属理想化基线。换真实传感器后必须重新评估 `alpha1..5`、`sigma_hit`、`max_beams`。
4. **`robot_radius=0.4` 的包络**：本轮未实测完整机器人（含机械臂与相机支架）的导航姿态 footprint。机械臂在启动时会执行一次 `home` 轨迹，之后保持稳定（joint1/2/3/4 ≈ 0/−1.0/0.70/0.30 rad，速度 ≈0），但**碰撞包络与 costmap footprint 的一致性未验证**。
5. **建议保留的诊断**：`/vector/cmd_vel_raw` 与 `/cmd_vel` 应当继续逐点记录（本轮 CSV 已证明两者相等），一旦 GUI teleop 或 `joy2twist` 被激活，`/cmd_vel` 会出现第二路非零来源，这是最容易污染底盘实验的隐患。

---

## 10. 第二轮（C3）：导航原地转向时的雷达扫描 yaw 误差

用户要求“进一步修改 `mecanum_drive_controller` 的 multiplier，减小导航原地转向角度较大时雷达扫描在 yaw 方向上的误差”。**先量化、再定位、最后只改有证据支撑的参数**，结论与“乘数就是主因”的直觉不同。

### 10.1 测量方法

新增 `scripts/tuning/scan_yaw_audit.py`。对每一帧 `/scan`：

1. 从 `/gazebo/dynamic_pose` 取该扫描时间戳附近的真值位姿，按文档固定的 `map_world_origin` 变换到 `map` 系（**这一步在第一版脚本里漏了，导致 raycast 完全对不上，已修正**），再叠加静态 `base_link → laser` 外参；
2. 用与 `map_lidar` 完全相同的占据语义与 raycast 算法重建一帧“应有扫描”；
3. 计算收到的扫描与重建扫描的逐束 RMS，以及使两者最贴合所需的 yaw 旋转量（best-fit）；
4. 同时用 `map_lidar` 的语义把“里程计 yaw 误差”拆出来：对展开后的 odom yaw 与真值 yaw 逐步求差，报告其**漂移**（常量偏置是正常的，会被 AMCL 的 `map→odom` 吸收）。

### 10.2 发现 1：扫描内容本身没有可测出的 yaw 误差

在第一次大角度审计（1020 帧被分析，覆盖两次 180° 原地转向、最高 0.5 rad/s）中：

| 指标 | 结果 |
|---|---|
| `rms_scan_vs_truth_raycast` | **0.000000 m**（abs_max 0.000000，n=1020） |
| `bestfit_yaw_shift_deg` | **0.0°**（abs_max 0.0，搜索格 1.0°） |
| 静态外参 `base_link→laser` | `(-0.01, 0.0, π)`，与 `/tf_static` 中 `rplidar_link→laser` 的 180° 一致 |

即：收到的扫描与“真值位姿下应有的扫描”**逐束完全一致**。这个方法的可分辨极限约为 `raycast 步长/最远距离 = 0.025/8.6 ≈ 0.17°`；因此**扫描内容的 yaw 误差 <0.2°**，比转向时的定位误差（1.5–2.2°）小一个数量级。**乘数不可能改善这一项**——乘数只影响轮速指令与里程计，`map_lidar` 只用 Gazebo 真值。

同时记录一个潜在脆弱点（本轮未改）：`ros_gz_bridge` 给 `/gazebo/dynamic_pose` 的**每一个** transform 都打了 `stamp = 0`，因此 `map_lidar` 走的是“用当前时刻当时间戳”的回退分支，位姿最多可能比时间戳旧一个真值周期（~17 ms，在 0.5 rad/s 下折合 ≤0.5°）。当前之所以没有暴露，是因为真值流（58.7 Hz）比扫描快，回退后仍能取到最新样本。若以后降低真值频率或扫描频率超过它，这里会变成真实误差源；正确修法是让 bridge 传递真实仿真时间戳，而不是继续依赖回退。

### 10.3 发现 2：乘数残留的 yaw 尺度误差（C3）

用全部 `slip1=0` 数据重新做系统辨识（P1 探针、C2 全量程、720° 大角度、re-fit 复验）：

- `A_v = 0.100071 m`（有效滚动半径）
- `A_w = 0.064130`（有效半轮距 `L_eff = 0.390108 m`）

据此把乘数从 C2 的 `1.0638 / 0.8852` 微调到 **C3 的 `1.0646 / 0.8866`**（改动量 +0.075% / +0.16%）。稳态复验结果：

| 配置 | 预测 `truth_wz/wz` | 等价 `odom/truth` yaw 尺度误差 | 180° 转向的 odom yaw 误差 |
|---|---:|---:|---:|
| C2（1.0638 / 0.8852） | 0.99915 | 0.085% | 0.15° |
| **C3（1.0646 / 0.8866）** | **0.99998 → 实测 0.99959** | **0.041%** | **0.07°** |

独立复验（`data/refit_verify`，4 个长时段旋转实验）：`A_w = 0.064104`，极差 0.000035（**±0.05%**）。再往下调就是在追测量噪声，因此**就此停止**，并把测量不确定度一并写入报告。

### 10.4 发现 3：转向 yaw 误差的主因是扫描率量化，不是乘数

`AMCL` 每收到一帧新扫描最多修正一次，因此机器人以 `wz` 旋转时，定位 yaw 存在 `wz / f_scan` 量级的固有量化/滞后：

```text
0.5 rad/s ÷ 30 Hz = 0.0167 rad/帧 = 0.96°/帧     （实测 rms 1.17°）
0.5 rad/s ÷ 60 Hz = 0.0083 rad/帧 = 0.48°/帧
```

实测（`nav_up.sh --teleport-initial` 后连发两个 180° 原地转向目标，目标容差 0.05 rad）：

| 配置 | 样本 | AMCL yaw 误差 峰值 均值 / 最差 | AMCL yaw 误差 rms 均值 / 最差 | 终点 yaw 误差 |
|---|---:|---:|---:|---:|
| `lidar_rate=30`（原默认） | 6 次转向 | 2.041° / 2.204° | 1.172° / 1.312° | 0.8–1.7° |
| **`lidar_rate=60`（C3）** | 4 次转向 | **1.599° / 1.671°** | **0.909° / 0.953°** | 1.0–1.5° |

两组分布**不重叠**：峰值 rms 由 1.172° 降到 0.909°（**−22%**），峰值由 2.041° 降到 1.599°（**−22%**），且全部目标仍 3/3 成功。代价为零：`/scan` 由 29.99 Hz 升到 **58.74 Hz**，`odom→base_link` TF 由 ~69 Hz 升到 **119.9 Hz**，而 RTF 由 0.915 变为 **0.917**（在噪声内）。`lidar_rate` 的上限是真值流的 ~59 Hz，因此 60 Hz 已是本配置能取到的实际上限。

### 10.5 本轮结论（对用户目标的直接回答）

1. **乘数已按要求进一步修改并验证**：`wheel_radius_multiplier 1.0638 → 1.0646`，`wheel_separation_x/y_multiplier 0.8852 → 0.8866`（`controllers.yaml`，理由与哈希见 `config_snapshot/changes.json`）。残余稳态 yaw 尺度误差由 0.085% 降到 **0.041%**，相当于 180° 转向里 **0.07°**。
2. **但这不足以改善“角度较大时扫描 yaw 误差”这个现象**，因为该现象的实测构成是：扫描内容误差 **<0.2°** + 里程计尺度误差 **0.07°** + **扫描率量化 ~1.0–1.2°**。第三项占了约 85%。
3. **因此真正有效的改动是把 `lidar_rate` 30 → 60 Hz（并同步 `odom_tf_rate` 50 → 100 Hz）**，实测把转向中的定位 yaw 误差 rms 降低 **22%**，且不影响实时率。该改动已写入 launch 默认值。
4. 若还要继续降低，按性价比排序是：把 `/gazebo/dynamic_pose` 的真实仿真时间戳打通（消除 17 ms 回退，理论上再省 ~0.5°）、降低 RPP 终点对正的角速度、或放宽对“原地转向过程中”精度的要求（终点精度已由 0.05 rad 容差保证在 1–1.5°）。

## 附：本报告引用的产物

| 路径（相对 `tuning_runs/run_20260910_172220/`） | 内容 |
|---|---|
| `data/baseline/`、`data/baseline_sweep/` | 基线指令矩阵与速度扫描 CSV + `metrics.json` + `identification.json` |
| `data/C1_sep_rad/`、`data/C1_sweep/` | 候选 C1 |
| `data/P1_slip0_unequal/` | `slip1=0` 物理探针 + 源码缺陷“修复前”证据 |
| `data/S2_fixed_unequal/` | 源码缺陷“修复后”证据 |
| `data/C2_final/` | 最优配置完整矩阵（含 3 次重复与 4 个未参与搜索的条件）+ `round_manifest.json` |
| `data/C2_rect/` | 闭环矩形测试 |
| `data/nav_C2/`、`data/nav_C2_raised/`、`data/nav_C2_tight/` | 导航回归（原平滑器 / 放开角速度 / 收紧终点朝向容差） |
| `data/bigturn/` | 大角度原地转向（±720°、180° 往复）稳态辨识数据 |
| `data/refit_verify/` | C3 乘数的独立复验（±720°、±360° 长时段旋转） |
| `data/refit_scan_audit/` | 扫描 yaw 一致性审计（1020 帧，含 0.5 rad/s 转向） |
| `data/nav_turn180_before2/`、`data/nav_turn180_scan30_r1/`、`_r2/` | 30 Hz 扫描下的 180° 原地转向 A/B 基线 |
| `data/nav_turn180_scan60/`、`data/nav_turn180_scan60_r2/` | 60 Hz 扫描下的 180° 原地转向 A/B |
| `data/comparison.json` | 基线/C1/C2 与验收目标的自动比对结果 |
| `config_snapshot/baseline/` | 改动前的逐文件副本 + sha256 + `GIT_STATE.txt` |
| `config_snapshot/changes.json` | 每次参数改动的审计日志（文件、路径、旧值、新值、理由、时间） |
| `config_snapshot/world_manifest.json` | 实验 world 相对原始 world 的差异与两侧 sha256 |
| `logs/` | 仿真、limiter、RViz、Gazebo GUI、导航、各轮运行的完整日志 |
| `screenshots/rviz_verified.png`、`screenshots/gazebo_gui.png` | 结束时 RViz 与 Gazebo GUI 的窗口截图（可用 `capture_window.py` 复现） |
| `urdf_sdf/` | 本轮真实展开的 URDF 与转换出的 SDF（用于核对摩擦/几何） |
