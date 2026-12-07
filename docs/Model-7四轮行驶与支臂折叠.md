# Model-7：原始轮子装配、90°折叠行驶

更新日期：2026-12-07。本版修正了先前将轮子直接改成竖直安装的错误。**旧版“0°行驶、0–60°向上折叠”的说明和测试结果已作废。**

## 1. 正确的形态关系

| 支臂角度 | 机器人形态 | 驱动 |
|---|---|---|
| 左右 0° | 原始 CAD 展开姿态，轮圈平面水平 | 禁止 |
| 0–90°之间 | 支臂带动轮子一起翻转 | 禁止 |
| 左右均 90° | 轮圈平面竖直，车轮在车身下方 | 允许 |

保留原始车身、支臂和四个轮子的 STL、visual 原点、joint 安装位置、父子连接和 CAD 惯量。轮子相对支臂没有增加 90°安装旋转。原网格里的螺旋桨仍然显示，但不提供飞行推力。

左右支臂是镜像运动：左侧绕 −X 转动，右侧绕 +X 转动。用户输入两侧正角度时，它们都向车身下方折叠。90°时轮轴从局部 Z 轴转到车体横向，车体由车轮支撑。

轮关节正方向统一为左侧局部 +Z、右侧局部 −Z；折叠后均映射到车体 +Y。这是角度/转速符号约定的修正，不改变轮轴所在直线或轮子安装姿态。

## 2. 现在怎么操作

本机已重新构建模型和插件。**先在原仿真启动终端按 Ctrl+C，关闭旧模型和 Gazebo，再重新启动。** 已经生成在 Gazebo 中的旧实体不会因为磁盘上的 URDF 更新而自动改变，已加载的插件也需要重新加载。

终端 A：

```bash
cd ~/sunchongping/fastslam_ws
bash run_model7.sh
```

启动后默认是 **0°展开形态**，应与原始装配一致。无飞行控制时，展开机器人会落在底部碰撞体上，这是当前地面仿真的预期状态。

终端 B：

```bash
source ~/miniconda3/etc/profile.d/conda.sh
conda activate fastslam_ros
cd ~/sunchongping/fastslam_ws
source install/setup.bash

# 先让两侧支臂一起向下折叠至 90°
ros2 run model7_sim control fold --left 90 --right 90
```

等待 `Arms reached target`，观察支臂带着轮子一起翻转、轮子接地并支撑车体。以默认速度完成 90°翻转大约需要 5–6 秒，具体受接触和实时仿真速度影响。

然后行驶：

```bash
# 前进 3 秒，结束自动停车
ros2 run model7_sim control drive --linear 0.12 --seconds 3

# 后退
ros2 run model7_sim control drive --linear -0.10 --seconds 2

# 左转；负 angular 值为右转
ros2 run model7_sim control drive --angular 0.5 --seconds 3

# 停车
ros2 run model7_sim control stop
```

恢复原始展开形态：

```bash
ros2 run model7_sim control unfold
```

此时两侧回到 0°，驱动被禁止。下次行驶需再次执行 `fold --left 90 --right 90`。

两侧仍可独立控制，例如：

```bash
ros2 run model7_sim control fold --left 30 --right 60
```

不对称折叠会改变车体支撑姿态，适合静止时检查机构，不是行驶模式。CLI 会根据真实关节反馈确认到位；20 秒未到位将报错。

## 3. 具体修改位置

| 文件 | 修正内容 |
|---|---|
| `src/model7_sim/scripts/generate_model.py` | 恢复四个原轮子 visual 和惯量，保留原 joint origin；轮碰撞圆柱沿局部 Z，不额外旋转；左右支臂镜像向下折叠，范围 0–π/2；重新计算 90°轮距 |
| `src/model7_sim/meshes/*wheel.STL` | 使用原 `Model-7/meshes` 中四个轮子网格 |
| `src/model7_sim/urdf/model7.urdf` | 由脚本生成的修正版 URDF |
| `src/model7_sim/src/fold_controller.cpp` | 接受 0–90°目标；仅两侧目标和实际角度均到达 90°附近时输出行驶指令 |
| `src/model7_sim/scripts/control.py` | CLI 接受 0–90°；行驶前检查是否处于 90°轮式模式 |
| `src/model7_sim/test/check_mounting.py` | 检查原安装位置、CAD visual 与惯量未变，以及 90°轮轴方向 |
| `src/model7_sim/test/smoke_sim.py` | 检查展开禁行、90°支撑、直行/转弯、停车、部分折叠禁行、再次折叠恢复行驶 |
| `src/model7_sim/test/check_launch.py` | 验证实际 launch、TF、CLI 折叠和行驶入口 |

原始 `Model-7/urdf/Model-7.urdf` 和静态预览脚本没有改动。

以后修改生成器或插件后，使用：

```bash
source ~/miniconda3/etc/profile.d/conda.sh
conda activate fastslam_ros
cd ~/sunchongping/fastslam_ws
python src/model7_sim/scripts/generate_model.py
colcon build --base-paths src/model7_sim --packages-select model7_sim \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

再重启仿真。不要只改生成的 URDF 后又运行生成器，否则手工修改会被覆盖。

## 4. 控制接口与参数

| 接口 | 类型 | 说明 |
|---|---|---|
| `/model7/cmd_vel` | `geometry_msgs/msg/Twist` | 外部速度，linear.x / angular.z |
| `/model7/fold_command` | `std_msgs/msg/Float64MultiArray` | `[左角,右角]`，单位 rad，范围 0–π/2 |
| `/model7/drive_cmd` | `geometry_msgs/msg/Twist` | 内部经过模式检查的速度，勿直接发布以绕过检查 |
| `/model7/joint_states` | `sensor_msgs/msg/JointState` | 六个物理关节状态 |
| `/model7/odom` | `nav_msgs/msg/Odometry` | Gazebo 世界位姿来源的仿真里程计 |
| `/tf`、`/tf_static` | TF | `model7/odom → model7/base_link → model7/body → 支臂 → 车轮` |

CLI 使用**度**，原始话题使用**弧度**。直接进入轮式模式：

```bash
ros2 topic pub --once /model7/fold_command std_msgs/msg/Float64MultiArray \
  '{data: [1.5707963267948966, 1.5707963267948966]}'
```

线速度限幅 ±0.3 m/s，角速度 ±1 rad/s；外部速度超过 0.5 秒未更新则停车。支臂采用有力矩/速度上限的物理电机闭环，保持最后一次目标，不直接传送关节位姿。

| 参数 | 当前值 |
|---|---|
| 支臂范围 | 0–90° |
| 支臂最大速度、力矩 | 0.35 rad/s、3 N·m |
| 行驶角度容差 | 实际角度距 90°小于 0.04 rad，目标距 90°小于 0.01 rad |
| 90°前轮轮距 | 0.17446 m |
| 90°后轮轮距 | 0.17432 m |
| 前后轮轴距 | 0.264 m |
| 轮碰撞半径、轴向厚度 | 0.065 m、0.030 m |
| 轮电机最大力矩 | 1 N·m |

轮距来自原 joint origin：例如前轮轮距 = 2×0.062 + 0.02516 + 0.02530。原始两侧纵向安装有毫米级差异，因此实际车体可能有很小倾角。

每次折叠指令会清空旧的速度。持续运行的外部速度发布器会在进入 90°模式后重新驱动车辆；逐步验收时建议使用有限时长 CLI。`stop` 仅停轮子，不改变支臂目标。

状态查询：

```bash
ros2 topic echo /model7/joint_states --once
ros2 topic echo /model7/odom --once
ros2 run tf2_ros tf2_echo model7/odom model7/base_link
```

## 5. 仿真范围

外观采用原 CAD，物理碰撞仍采用简化的底板/支臂 box 和轮圈 cylinder，以提高接触稳定性。轮胎碰撞厚度、电机参数未经过实物标定；没有完成精细自碰撞或实物机械干涉验证。原 STL 包含的细小结构、桨叶不会全部参与碰撞。

本次未实现飞行、雷达、IMU 或 FastSLAM 接入。当前里程计来自 Gazebo 世界位姿，不能当作真实轮编码里程计精度验证。

若新窗口仍显示上一版黑色实心竖直轮胎，说明仍在运行旧实体/旧安装：关闭仿真，按第 3 节重新生成、构建、source，再运行 `bash run_model7.sh`。新的展开状态应显示原始白色轮圈。

若折叠超时，先确认 Gazebo 未暂停、模型没有被障碍物卡住，并查看 `/model7/joint_states`。若 `model7_sim` 找不到，应重新 source；若插件找不到，应由 `run_model7.sh` 启动新的服务端。

首次使用请采用独立空世界。放入已有世界时，必须在启动那个 Gazebo 服务端前设置：

```bash
source install/setup.bash
export GAZEBO_PLUGIN_PATH="$PWD/install/model7_sim/lib${GAZEBO_PLUGIN_PATH:+:$GAZEBO_PLUGIN_PATH}"
```

启动原场景后，另开已 source 工作区的终端执行：

```bash
ros2 launch model7_sim sim.launch.py start_gazebo:=false x:=1 y:=1
```

选择实际空位置。已有服务端不会继承另一个终端后来设置的插件路径。

## 6. 验证方法

```bash
python src/model7_sim/test/check_mounting.py
python src/model7_sim/test/smoke_sim.py
python src/model7_sim/test/check_launch.py
```

后两项需激活 `fastslam_ros` 并 source 工作区，使用 ROS_DOMAIN_ID=89、Gazebo 端口 11389，测试结束自动关闭自己启动的进程。不要同时运行两项测试，确保该测试端口空闲。物理测试数据保存在 `src/model7_sim/test/result.json`，仅 `configuration=original_mount_fold90` 的数据适用于本版。

### 本版实测结果

2026-12-07，无界面 Gazebo 动力学验证及实际 launch/CLI 验证均通过：

- 90°目标：实际左 89.994°、右 89.988°。
- 进入轮式模式后车体原点高度约 0.189 m。
- 0.12 m/s 指令持续 3 秒，前进约 0.350 m。
- 0.6 rad/s 左转指令持续 4 秒，实际转角约 0.921 rad；四轮滑移转向存在明显滑移，不能按指令积分推断精确转角。
- 展开后重新折叠到 90°，再次行驶约 0.200 m。
- 展开禁行、部分折叠禁行、速度指令超时停车均通过；这些状态检查采样窗口内的位移均小于 0.2 mm。
- 原安装关系回归检查通过；实际启动入口的 90°折叠、行驶、停车、TF 验证通过。尚未在 GUI 中人工确认本版外观，启动后可对照原图观察折叠过程。

## 7. 新服务端退出，却显示模型生成成功

若同时出现 `gzserver exit code 255`、`Successfully spawned entity`，且折叠命令提示 `Controller unavailable`，请检查 `~/.gazebo/server-11345/gzserver.log` 与 `default.log`。本次实际原因是旧 Gazebo 占用端口（`Address already in use`），生成服务将模型导入旧实例，旧实例又缺少新插件路径（`Failed to load plugin libmodel7_fold_controller.so`）。

修复步骤：在各个旧仿真的启动终端按 Ctrl+C（仅关窗口不一定关闭服务端），用 `pgrep -a gzserver` 查看是否仍有服务端，再运行 `bash run_model7.sh`。不要因为已有“模型生成成功”消息就认为新服务端正常。

启动文件现已增加端口预检查；发现占用时，会在启动任何子进程、生成任何模型之前中止并给出中文提示。`start_gazebo:=false` 加入已有世界的模式不受影响，但已有服务端必须预先具备正确插件路径。GUI 中的 libcurl TLS 报错不能解释这次控制器缺失，先解决服务端和插件加载问题。
