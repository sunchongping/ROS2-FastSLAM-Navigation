# Model-7 导入 Gazebo 完整操作指南

> 后续已新增可行驶、可折叠版本，见 [四轮行驶与支臂折叠操作指南](Model-7四轮行驶与支臂折叠.md)。本文保留原静态预览步骤。

检查日期：2026-12-06。模型位置：`~/sunchongping/fastslam_ws/Model-7`。

## 1. 检查结论

可以导入。当前机器实际环境是 Ubuntu 22.04、Conda 环境 `fastslam_ros`、ROS 2 Humble、Gazebo Classic 11.15.1。ROS 不在 `/opt/ros`，不要照搬 `source /opt/ros/humble/setup.bash`。已有依赖足以进行模型预览，无需重新安装 Gazebo。

该目录是 SolidWorks 导出的 **ROS 1 catkin 包**，不是已经适配当前工程的 ROS 2 包。包含 7 个 link、6 个 joint 和 7 个 STL，根 link 为 `body`，总质量约 1.63 kg。STL 坐标尺寸在米量级，不应直接再乘 0.001。

当前文件存在以下问题：

| 内容 | 实际情况 | 处理方式 |
|---|---|---|
| `launch/gazebo.launch` | ROS 1 的 `spawn_model`、`tf`、`rostopic` | 当前使用 ROS 2 的 `spawn_entity.py` |
| `package.xml`、CMake | catkin；包名 `Model-7` 不符合推荐命名规则 | 正式移植时新建 `model7_description` ament 包 |
| STL URI | `package://Model-7/meshes/...`，当前未安装为 ROS 2 包 | 预览脚本生成本机绝对 `file://` URI |
| TF | 原 launch 引用了不存在的 `base_link` 和 `base_footprint` | 预览不用该 launch；后续建立真实 TF 树 |
| 关节 | 六个关节全部 `velocity="0"` | 动力学阶段依据实际参数修正 |
| 车轮轴 | 前轮 `0 0 -1`，后轮 `0 0 1`，所有 joint 的 rpy 为 0 | 需核对 CAD 坐标，不能直接挂差速插件 |
| 控制、传感器 | 无驱动、激光雷达、IMU 插件 | 导入本身不会产生 `/cmd_vel` 驱动、`/scan` 或 `/odom` |
| RViz launch | ROS 1 格式，引用的 `urdf.rviz` 缺失 | 不能直接用于 ROS 2 |

网格零姿态下，整机包围盒约为 X=0.451 m、Y=0.502 m、Z=0.092 m。这个高度及轮子沿 Z 轴旋转的定义值得检查：可能是 CAD 导出的装配姿态/局部坐标问题。仅凭 URDF 不能确定真实机械安装姿态，因此本次保留几何姿态，不擅自旋转车轮。

## 2. 已准备好的文件

`Model-7/gazebo_import/` 下有：

- `prepare_preview.py`：读取原 URDF，检查网格存在，将 URI 改为绝对路径，给空材质名分配名称，生成静态预览。
- `model7_preview.urdf`：自动生成的预览文件；全部关节固定、整个模型静态，适合检查装配外观。
- `spawn_preview.sh`：重新生成预览，并调用 ROS 2 导入服务。

原始 `urdf/Model-7.urdf` 和原 launch 均未修改。静态预览不会掉落、散架或响应速度命令；它会悬在指定高度。移动项目目录后，重新运行脚本即可更新绝对路径。不要手动修改生成文件来做正式动力学模型。

## 3. 推荐操作：在空世界中导入

先关闭自己此前打开的 Gazebo 仿真（在对应终端按 Ctrl+C），避免默认 Gazebo 端口冲突。不要同时运行原 `run_simulation.sh` 和下面的新 Gazebo 服务端。

### 终端 A：激活环境、启动 Gazebo

```bash
source ~/miniconda3/etc/profile.d/conda.sh
conda activate fastslam_ros
cd ~/sunchongping/fastslam_ws
source install/setup.bash

# 确认环境：应显示 humble、Gazebo 11.x，并返回 gazebo_ros 路径
echo "$ROS_DISTRO"
gazebo --version
ros2 pkg prefix gazebo_ros

ros2 launch gazebo_ros gazebo.launch.py
```

等待 Gazebo 窗口出现地面。首次加载界面可能稍慢。无桌面的机器可以使用 `gui:=false`，但不能因此看到模型画面。

### 终端 B：导入模型

```bash
source ~/miniconda3/etc/profile.d/conda.sh
conda activate fastslam_ros
cd ~/sunchongping/fastslam_ws
source install/setup.bash

bash Model-7/gazebo_import/spawn_preview.sh
```

脚本等价于：

```bash
python3 Model-7/gazebo_import/prepare_preview.py
ros2 run gazebo_ros spawn_entity.py \
  -entity model7_preview \
  -file "$PWD/Model-7/gazebo_import/model7_preview.urdf" \
  -x 0 -y 0 -z 0.15 -timeout 60
```

成功时终端应报告实体生成成功；Gazebo 左侧 Models 中应有 `model7_preview`。选中模型并调整相机观察；它仅约半米宽，在大场景中可能显得很小。请重点检查轮子是否竖直、左右臂装配是否正确，以及 STL 是否缺失。

本步骤无需 `colcon build`：直接读取 URDF 文件，并通过绝对路径加载网格。不需要把原 ROS 1 包直接复制进 `src`。

### 重复导入

同名实体不能重复生成。先删除旧预览，再运行脚本：

```bash
ros2 service call /delete_entity gazebo_msgs/srv/DeleteEntity \
  "{name: 'model7_preview'}"
bash Model-7/gazebo_import/spawn_preview.sh
```

删除操作仅针对该预览。完成后在终端 A 按 Ctrl+C 关闭本次启动的 Gazebo。

## 4. 加入现有 FastSLAM 场景

如果已有 `bash run_simulation.sh` 启动的 Gazebo 正在运行，**不再启动终端 A 的空世界**。在另一个已激活环境并 source 工作区的终端执行：

```bash
cd ~/sunchongping/fastslam_ws
python3 Model-7/gazebo_import/prepare_preview.py
ros2 run gazebo_ros spawn_entity.py \
  -entity model7_preview \
  -file "$PWD/Model-7/gazebo_import/model7_preview.urdf" \
  -x 1 -y 1 -z 0.15 -timeout 60
```

根据场景选择空位置，示例 `(1,1)` 不保证在所有地图中空闲。这只是把新模型作为静态物体加入世界；原 TurtleBot3 仍然承担移动和建图功能，模型不会自动替代它。

## 5. 从外观预览到可运动机器人

以下是下一阶段的实施顺序，不是当前脚本已经完成的功能。

1. **核对 CAD 装配与坐标。** 明确车体前方 X、左方 Y、上方 Z，核对每个轮子实际轮轴。当前轮子 joint 坐标不符合常见四轮地面车的横向轮轴定义。如果修改 link 坐标，visual、collision、inertial 和 joint 变换必须一致，不能只把 axis 改成 Y 就算完成。
2. **确定左右臂自由度。** 它们究竟是主动关节、被动悬挂还是应固定的结构，需要依据实物决定。先固定臂建立基本可驾驶模型，再加入真实悬挂是可选的调试路径。
3. **新建 ROS 2 描述包。** 建议路径 `src/model7_description`，使用 `ament_cmake`，安装 `urdf/meshes/launch` 到 share；网格引用改为 `package://model7_description/meshes/...`，launch 中从包 share 路径解析。不要继续沿用原 catkin 清单。
4. **补足动力学参数。** 轮子 continuous joint 使用真实且大于零的速度上限、合理力矩和阻尼；检查惯量、重心、摩擦和接触。约 17.7 万三角面的 CAD 网格同时用于碰撞，可能增加计算量，建议外观保留 STL，碰撞改用尺寸匹配的 box/cylinder 等简单几何体。
5. **添加底盘驱动。** 对当前 Gazebo Classic + ROS 2 环境可考虑 `libgazebo_ros_diff_drive.so`，设置两对左右轮关节、实测轮距和轮径，以及 `/cmd_vel`、`/odom`、里程计与底盘 frame。四轮滑移转向还需调接触和侧向摩擦。轮轴方向不一致时需先统一坐标与转动符号。
6. **发布 TF 和关节状态。** `robot_state_publisher` 发布车体内部 TF；Gazebo 的关节状态插件或控制器发布真实 `/joint_states`，不要用 GUI 虚构状态替代物理状态。可添加无惯量 `base_link` 固定父 link 连接原 `body`，保留 body 的惯量。明确 `odom → base_link → body → 传感器`，避免多个节点重复发布同一 TF。
7. **添加雷达/IMU。** 定义实际安装位姿及对应 frame，配置 `/scan` 与 IMU topic。现有工程有雷达插件 ABI 兼容修复，新增传感器时应沿用 `run_simulation.sh` 中的 `.gazebo_compat/lib` 设置。
8. **接入 FastSLAM。** 用新模型替换原 spawn 节点，检查算法实际订阅的 topic、frame、时间戳和 `use_sim_time`。如果启用现有轮速+IMU EKF，需要统一原始/融合 odom 和 TF 的发布责任。

建议验收顺序：正确显示 → 落地稳定 → 单轮方向 → 四轮直行/转弯 → `/odom` 和 TF → 雷达/IMU → SLAM。每一步成功后再进入下一步。

## 6. 常见报错

| 现象 | 排查方法 |
|---|---|
| `ros2: command not found` | 每个终端都执行 conda 激活；不是只在第一个终端执行 |
| 找不到 `gazebo_ros` | 确认激活 `fastslam_ros`，执行 `ros2 pkg prefix gazebo_ros` |
| `Unicode strings with encoding declaration are not supported` | 已修复生成脚本：输出 UTF-8 XML 时不带编码声明；重新运行 `spawn_preview.sh` 即可重新生成，无需修改系统的 spawn_entity.py |
| 等待 `/spawn_entity` 超时 | 应通过 `ros2 launch gazebo_ros gazebo.launch.py` 启动；裸 `gazebo` 可能没有加载 ROS factory；两个终端 ROS_DOMAIN_ID 应一致 |
| `Address already in use` | 默认 Gazebo 端口可能被另一个实例占用；关闭自己旧的仿真终端，不要盲目 kill 所有进程 |
| 实体已存在 | 用上面的 `/delete_entity` 删除旧预览，或者换 `-entity` 名称 |
| 有模型条目但看不到 | 聚焦模型、检查位置与相机距离，查看服务端/客户端是否报告 mesh 加载失败 |
| `package://Model-7` 无法解析 | 导入的是原始 URDF；应使用脚本生成的 `gazebo_import/model7_preview.urdf` |
| 模型悬空且不能移动 | 这是当前静态预览的预期行为；尚未建立运动模型 |
| 车轮看起来横躺 | 核对原 CAD 装配和局部坐标；不要用整车随意旋转掩盖局部变换问题 |
| RViz 没有机器人 | Gazebo 实体和 RViz 是不同链路；本预览没有启动 robot_state_publisher，需要另行配置描述和 TF |
| 界面崩溃/黑屏 | 检查桌面 DISPLAY、显卡驱动及 Gazebo 日志；可先 `gui:=false` 区分服务端与渲染问题 |

## 7. 检查记录与适用范围

已检查本机 ROS/Gazebo 版本、完整模型文件、STL 二进制尺寸、link/joint 树与所有网格路径。生成的预览已通过与 `spawn_entity.py` 相同的 lxml Unicode 字符串解析、本机 `check_urdf` 解析及 `gz sdf -p` 转换，转换后保留 7 个 visual 和 7 个 collision，static=1。Gazebo 实体生成及 GUI 视觉结果仍需按上文在桌面环境验收；不能把 URDF 解析成功当作动力学验证成功。

这里明确针对 **Gazebo Classic 11 + ROS 2 Humble**。Gazebo Classic 已于 2025 年 1 月结束生命周期；本指南复用现有工程。若以后迁移现代 Gazebo，应改用 `ros_gz_sim` 等工具，并迁移控制/传感器插件，不能混用本指南的 `gazebo_ros` 命令。

官方参考：

- URDF 在 Gazebo 中的几何、惯量和物理配置：https://classic.gazebosim.org/tutorials/?tut=ros_urdf
- ROS 2 Gazebo Classic 工具源码与说明：https://github.com/ros-simulation/gazebo_ros_pkgs/tree/ros2/gazebo_ros
- Classic ROS 2 迁移到现代 Gazebo 的区别：https://gazebosim.org/docs/harmonic/migrating_gazebo_classic_ros2_packages/
