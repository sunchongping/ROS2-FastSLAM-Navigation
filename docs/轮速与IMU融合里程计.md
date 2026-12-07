# 轮速与 IMU 融合里程计

本次修改将 `/calc_odom` 的来源从速度指令积分改为实际轮关节反馈与 IMU 融合。建图与导航仍使用原来的 `/calc_odom` 接口；`mapping_pkg`、`mapping_cpp_core`、`custom_msgs` 和 SLAM 参数未改动。

## 数据链路

```text
Gazebo /joint_states
  → wheel_odometry（保留原 executable 名 turtlebot3_custom_simulation）
  → /wheel_odom ─┐
                ├→ wheel_imu_ekf → /calc_odom → delta_publisher → /delta → 原 SLAM
Gazebo /imu ────┘
```

`/cmd_vel` 继续驱动 Gazebo，轮式里程计不再订阅它，EKF 也明确设置 `use_control: false`。

轮节点按 `wheel_left_joint`、`wheel_right_joint` 的名称查找实际转角，使用消息时间戳计算位移与速度。首次采样建立基准；重复时间戳不更新；缺少轮位置或 NaN 数据被拒绝。时间回退时重置本地轮式位姿，超过 0.5 秒的采样间隔重新建立编码器基准，避免将不连续采样当作一次正常运动。完整仿真重置后建议同时重启建图，以免旧地图继续接收新坐标起点。

Gazebo 连续轮关节位置按未折返的弧度处理。接入真实编码器时，需要驱动层正确处理计数溢出与角度折返。

EKF 使用二维模式，只融合轮式前向速度、侧向零速度约束及 IMU 的偏航角速度。不融合轮式积分位姿，避免重复使用同一编码器信息；不使用 IMU 加速度或绝对姿态。轮式消息仍提供原始积分位姿用于诊断，其位姿协方差设为大值，不能当作高精度位姿观测。

## 里程计算法流程

整个算法由两个估计阶段构成：轮节点从实际关节位置计算轮式里程计；EKF 将轮式速度与 IMU 角速度融合，输出连续的位姿与速度。最终 `/calc_odom` 的位姿由 EKF 维护，不是直接转发轮节点已经积分好的位姿。

```text
实际左右轮位置 + 时间戳                    IMU 角速度 + 时间戳
            │                                      │
按关节名称取值、检查数据与时间               通过 TF 转换到机器人坐标系
            │                                      │
计算轮转角差 → 左右轮行程                    取偏航角速度 ωz
            │                                      │
得到前向速度 vx、轮式角速度 ωwheel                  │
            │                                      │
发布 /wheel_odom                                   │
            │                                      │
仅选择 vx、vy=0 及其协方差 ─────────┬───────────────┘
                                    │
                       EKF 按测量时间进行预测与更新
                                    │
                     输出融合位姿、速度、协方差与 TF
                                    │
                              /calc_odom
                                    │
                 相邻位姿转换为 dr1、dt、dr2 → 原 SLAM
```

### 第一步 获取实际轮运动与时间间隔

输入为 `sensor_msgs/JointState` 中左右轮的累计转角 `φL`、`φR`，单位是弧度。当前节点使用 `position` 的差分，不读取 `velocity` 数组，也不读取 `/cmd_vel`。

设当前与上一条有效测量的时间分别为 `tk`、`tk−1`：

```text
ΔT  = tk − tk−1
ΔφL = φL,k − φL,k−1
ΔφR = φR,k − φR,k−1
```

这里用 `ΔT` 表示时间间隔，避免与后续 `DeltaOdom.dt` 的平移距离混淆。首次收到数据只保存基准，不将轮子的初始累计转角解释为机器人刚刚发生的运动。只有有效且时间连续的两次测量才进入计算。

### 第二步 计算轮式位移与速度

设轮半径为 `r = 0.033 m`，轮距为 `b = 0.160 m`：

```text
ΔsL = r × ΔφL
ΔsR = r × ΔφR

Δs      = (ΔsR + ΔsL) / 2
Δθwheel = (ΔsR − ΔsL) / b

vx     = Δs / ΔT
ωwheel = Δθwheel / ΔT
vy     = 0
```

`vx` 为机器人坐标系中的前向速度，`ωwheel` 为轮差推算的角速度。`vy = 0` 是差速机器人通常不能横向运动的运动学约束，不是独立传感器测量；发生侧滑时，该约束也可能不成立。

轮节点同时维护诊断用的轮式位姿。当前代码使用圆弧积分，而非直接沿起始朝向平移：

```text
h = Δθwheel / 2
c = Δs × sin(h) / h                 # h 接近 0 时取 c = Δs

xwheel ← xwheel + c × cos(θwheel + h)
ywheel ← ywheel + c × sin(θwheel + h)
θwheel ← wrap(θwheel + Δθwheel)
```

这组位姿、速度和协方差一起发布到 `/wheel_odom`。**当前 EKF 只选择其中的 `vx` 和 `vy`，不选择轮式位姿或 `ωwheel`。** 轮式角速度仍保留在消息中，可用于与 IMU 对照诊断。

### 第三步 选择并统一传感器观测

IMU 输入为 `/imu`。EKF 根据消息的 `header.frame_id` 和 TF 外参，将角速度及其协方差转换到 `base_footprint`，再按配置使用绕机器人竖直轴的角速度 `ωimu`。

两类观测可以写为：

```text
轮式观测：zwheel = [vx, 0]ᵀ       → 约束前向速度与侧向速度
IMU 观测：zimu   = [ωimu]         → 约束偏航角速度
```

当前没有融合 IMU 的绝对航向和线加速度，也没有将 IMU 加速度二次积分成位置。航向主要通过角速度随时间积分获得，仍会受陀螺仪偏置影响。

两路消息不必同时到达。EKF 按测量时间处理队列，必要时先将状态预测到相应测量时刻，再使用该条观测更新；`30 Hz` 是滤波器的目标输出频率，不代表强制把所有传感器重采样为同步的 30 Hz 数据。

### 第四步 EKF 预测

`robot_localization` 内部使用 15 维状态：

```text
X = [x, y, z, roll, pitch, yaw,
     vx, vy, vz, vroll, vpitch, vyaw,
     ax, ay, az]ᵀ
```

本项目设置 `two_d_mode: true`，约束非平面运动分量。预测由已有的状态和运动模型完成，当前配置不使用控制指令。

下面用忽略加速度项的平面简化式解释位置、朝向和体坐标系速度之间的关系；这不是另行实现的 EKF，也不代表库内部完整的 15 维模型：

```text
x⁻   ≈ x + (vx × cos(yaw) − vy × sin(yaw)) × ΔT
y⁻   ≈ y + (vx × sin(yaw) + vy × cos(yaw)) × ΔT
yaw⁻ ≈ wrap(yaw + vyaw × ΔT)
```

更一般地，预测写为：

```text
X⁻ = f(X, ΔT)
P⁻ = F P Fᵀ + QΔT
```

`P` 是状态误差协方差；`F` 是运动模型对状态的雅可比矩阵；`QΔT` 在这里表示本时间步累积的过程噪声协方差。当前 YAML 没有显式覆盖 `process_noise_covariance`，使用已安装库的默认设置。

### 第五步 EKF 测量更新

收到一条轮式或 IMU 观测后，滤波器选取该观测实际约束的状态分量，计算预测与测量的差异，再更新状态：

```text
残差：        e = z − H X⁻
残差协方差：  S = H P⁻ Hᵀ + R
卡尔曼增益：  K = P⁻ Hᵀ S⁻¹
状态更新：    X⁺ = X⁻ + K e
协方差更新：  P⁺ = (I − KH) P⁻ (I − KH)ᵀ + K R Kᵀ
```

`H` 从状态中选择本条消息的观测分量，`R` 来自测量协方差。轮式更新直接约束 `vx`、`vy`；IMU 更新直接约束 `vyaw`，并可通过状态之间的相关性影响其他估计分量。因此融合不是将“轮式位姿”和“IMU 位姿”简单取平均。

当前轮节点与融合配置中的协方差使用如下：

| 数据 | 当前设置 | 是否参与融合 |
| --- | --- | --- |
| 轮式 `vx` 方差 | `0.0025 (m/s)²`，对应标准差 `0.05 m/s` | 是 |
| 侧向零速度 `vy` 方差 | `0.0025 (m/s)²` | 是，作为非侧滑约束 |
| 轮式角速度方差 | `0.01 (rad/s)²` | 否，仅随轮式消息发布 |
| 轮式位姿协方差对角项 | `1e6` | 否 |
| IMU 角速度协方差 | 来自 `/imu.angular_velocity_covariance`，经坐标变换处理 | 使用偏航角速度对应观测 |

这些轮式方差是初始配置值，尚未通过传感器标定得到。测量方差越小，滤波器通常越信任该测量，但不能用过小方差来掩盖轮子打滑。当前状态向量也没有单独的陀螺仪偏置状态，不能将这种融合视为自动完成 IMU 偏置标定。

### 第六步 输出并交给原建图流程

EKF 将融合状态发布为 `nav_msgs/Odometry`，话题重映射到 `/calc_odom`：

- 位姿位于 `calc_odom` 坐标系。
- 子坐标系为 `calc_base_footprint`，同时发布相应估计分支 TF。
- 输出包含融合后的位姿、速度以及协方差。

原 `delta_publisher` 保持不变，读取相邻融合位姿 `(x0, y0, θ0)` 与 `(x1, y1, θ1)`：

```text
Δx = x1 − x0
Δy = y1 − y0
dt = sqrt(Δx² + Δy²)                 # 单位 m，不是时间

若 dt > 1e-6：
    dr1 = wrap(atan2(Δy, Δx) − θ0)
    dr2 = wrap(θ1 − θ0 − dr1)
否则：
    dr1 = 0
    dr2 = wrap(θ1 − θ0)
```

这些增量通过 `/delta` 进入原来的粒子预测和激光更新。当前接口没有传递 EKF 协方差，SLAM 仍使用原来的运动噪声参数；本次收益来自输入运动估计更贴近实际，而非改变 SLAM 内部滤波算法。

### 顶墙场景中的算法行为

当机器人收到前进指令但轮子被挡住时，`ΔφL ≈ ΔφR ≈ 0`，轮式观测给出 `vx ≈ 0`。如果车身也没有转动，IMU 给出 `ωimu ≈ 0`，EKF 会在连续观测更新下趋于静止。由于滤波过程存在动态响应和传感器噪声，刚接触墙的一瞬间不保证估计速度立即精确变成零。

如果轮子仍然空转，则 `vx` 观测可能继续为正，而 IMU 偏航角速度为零。这两项观测可以同时符合“匀速直行”，因此现有算法不能单靠它们确定车身被墙挡住。要识别这种情况，需要额外的可信平移观测或打滑判据，未包含在本次实现中。

## 配置与启动

- `src/turtlebot3_custom_simulation/param/wheel_imu_ekf.yaml`：融合变量、输入话题、频率和坐标系。
- `src/turtlebot3_custom_simulation/launch/wheel_imu_odometry.launch.py`：独立启动轮节点和 EKF，输出重映射为 `/calc_odom`。
- 六个 `custom_*.launch.py` 已统一包含该启动文件。
- 新增运行依赖 `robot_localization`，必须安装到运行 ROS 的 `fastslam_ros` 环境。本机已新增 `ros-humble-robot-localization 3.5.3`、`ros-humble-geographic-msgs 1.0.6` 和 `geographiclib-cpp 2.5.2`，没有升级或替换原有包。安装清单保存在 `param/ekf-conda-explicit.txt`（仅适用于这套 Linux x86_64 Conda 环境）。

正常使用原仿真入口即可，不要在完整仿真 launch 之外再启动一套融合节点：

```bash
conda activate fastslam_ros
cd /home/why/sunchongping/fastslam_ws
source install/setup.bash
./run_simulation.sh
```

另一个终端按原方式启动建图：

```bash
conda activate fastslam_ros
cd /home/why/sunchongping/fastslam_ws
source install/setup.bash
ros2 launch mapping_pkg mapping.launch.py
```

如果已有仿真只提供传感器和 TF，可单独启动融合链路：

```bash
ros2 launch turtlebot3_custom_simulation wheel_imu_odometry.launch.py
```

必须先停止旧版自定义里程计进程，确保 `/calc_odom` 只有 EKF 一个发布者。

## TF 的分工

保留 Gazebo 原有的 `odom → base_footprint` 以及机器人 URDF 中的传感器变换。EKF 的输入参考体坐标系为 `base_footprint`，因此可通过 URDF 的固定外参将 IMU 角速度转换到机器人坐标系。

EKF 设置 `base_link_frame_output: calc_base_footprint`，只发布估计分支 `calc_odom → calc_base_footprint`。原轮式节点不再发布 TF。这样不会给实际 `base_footprint` 增加第二个父坐标系，也不会让 IMU 转换依赖不可靠的估计世界位姿。

仿真 launch 保留 `map → odom` 和 `map → calc_odom` 静态变换，两个发布节点名称已改为不同名称。此处沿用项目现有的显示结构，没有改造 SLAM 的全局 TF 方案。

## 检查与回归

```bash
ros2 topic info /calc_odom -v
ros2 topic hz /joint_states
ros2 topic hz /imu
ros2 topic hz /wheel_odom
ros2 topic hz /calc_odom
ros2 topic echo /wheel_odom --once
ros2 topic echo /calc_odom --once
```

`/calc_odom` 应只有一个发布者，消息坐标系应为 `calc_odom`，子坐标系应为 `calc_base_footprint`。运行时留意 `/diagnostics` 和 EKF 日志中的传感器及变换错误。

合成输入集成测试脚本使用独立 ROS domain 186，启动真实轮节点和 EKF，验证编码器基准、乱序关节数组、轮停但指令前进、正常行驶、停止、IMU 转动、输出 TF，以及无效样本处理。它不启动 Gazebo，不向用户仿真 domain 发送控制指令：

```bash
python src/turtlebot3_custom_simulation/test/check_wheel_imu_pipeline.py
```

## 本次验证结果

2026-12-06：C++ 编译通过，七个 launch 文件可加载。真实轮节点与 robot_localization EKF 的合成输入集成测试全部通过，包括轮停但持续发送前进指令、轮速行驶与停止、IMU 旋转、唯一 `/calc_odom` 发布者、独立输出 TF、异常样本、时间回退及长间隔重新建立基准。

测试使用独立 domain 的合成传感器输入，尚未进行 Gazebo 真实碰撞或持续打滑的端到端测试。

## 撞墙时能改善什么

轮子被挡住而停止转动时，轮式前向速度将接近零，不会再因为持续的前进指令而积分出虚假的位移。实际发生偏转时，IMU 提供偏航角速度反馈。

若轮子仍空转打滑，轮式里程计仍会认为有平移；只融合陀螺仪不能可靠消除此误差。本次没有加入激光里程计、碰撞检测、零速度检测或动态 SLAM 噪声调整。轮式速度协方差是可调整的初始参数，并非通过真实传感器标定得到。

传感器完全中断也不等于机器人停止：EKF 在超时后会继续预测。应监控传感器输入，不能把缺失消息当作零速度测量。

参考：robot_localization 的 [EKF 参数说明](https://github.com/cra-ros-pkg/robot_localization/blob/humble-devel/params/ekf.yaml)。
