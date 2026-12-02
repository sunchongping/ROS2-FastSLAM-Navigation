# Gazebo 黑屏与雷达插件崩溃排查记录

日期：2026-12-02  
项目：`/home/why/sunchongping/fastslam_ws`  
Conda 环境：`fastslam_ros`

## 1. 问题现象

运行仿真 launch 后，Gazebo 窗口黑屏。日志先显示机器人生成成功，随后后台进程崩溃：

```text
Spawn status: SpawnEntity: Successfully spawned entity [burger]
gzserver: pthread_mutex_lock.c:94: ___pthread_mutex_lock:
Assertion `mutex->__data.__owner == 0' failed.
[ERROR] [gzserver-1]: process has died [..., exit code -6, ...]
```

`Successfully spawned entity` 仅说明生成服务返回成功，不代表后续传感器初始化和仿真运行正常。`exit code -6` 对应 SIGABRT；窗口仍在，并不意味着后台仍在运行。

## 2. 最终原因

**Gazebo 本体与 ROS 雷达插件对内部对象的内存布局理解不一致，导致插件访问了错误的互斥锁地址。**

雷达涉及两个部分：

- Gazebo 自带的 RaySensor：模拟激光测距。
- ROS 插件 `libgazebo_ros_ray_sensor.so`：将传感器输出转换成 ROS `/scan` 消息。

本次崩溃发生在第二部分订阅 Gazebo 激光扫描数据时，而不是场景加载或窗口渲染阶段。

本机二进制检查发现：

- `libgazebo_transport.so.11` 的 `gazebo::transport::Node` 构造函数在对象偏移 `0x1d0` 初始化相关递归互斥锁。
- 原 `libgazebo_ros_ray_sensor.so` 的 `Node::Subscribe` 在偏移 `0x1d8` 调用 `pthread_mutex_lock`。
- 两者相差 8 字节，构成了直接的二进制接口（ABI）不兼容证据。

`Node` 内嵌包含 TBB `task_group` 的对象。Gazebo 的布局与 TBB 2021 头文件一致，而当前环境安装了 TBB 2022.3.0。使用 TBB 2021.13.0 头文件重编译雷达插件后，机器人加载与激光数据接收测试通过，支持上述原因判断。

没有查询原插件的完整构建日志，因此未确认它具体使用过哪个 TBB 构建版本；不能仅凭当前安装版本反推出全部构建历史。

### 安装来源与版本

| 包 | 版本 | 包记录中的来源 |
| --- | --- | --- |
| gazebo | 11.15.1，构建 `orignameh768c238_204` | conda-forge |
| libboost 等 Boost 包 | 1.86.0 | conda-forge |
| ros-humble-gazebo-plugins | 3.9.0，构建 `np126py311hbc2a38a_13` | robostack-humble |
| ros-humble-gazebo-ros | 3.9.0 | robostack-humble |
| ros-humble-turtlebot3-gazebo | 2.3.4 | robostack-humble |
| tbb / tbb-devel | 2022.3.0 | 本机 Conda 包记录 |

同一个 Conda 环境中所有库都能找到，不代表它们编译时的对象布局一定兼容。系统提供 `libc`、`libpthread` 本身也是正常现象，不能仅凭这些路径判断库冲突。

## 3. 排查过程

### 第一步：区分黑屏与后台崩溃

关注 `gzserver` 的错误，而不是仅看窗口是否出现。参数弃用警告、Gazebo Classic 停止维护提示以及 IMU 的参考姿态提示，都不是这次崩溃的直接证据。

关闭已有仿真优先在启动终端按 Ctrl+C。必要时检查残留：

```bash
pgrep -a -x 'gazebo|gzserver|gzclient'
```

对确认的残留 PID 先使用 `kill -TERM PID`；仍不退出才用 `kill -KILL PID`。若 PID 变化，应先停止自动重启它的 launch。

### 第二步：检查动态库

```bash
conda list -n fastslam_ros | grep -E 'gazebo|boost'
cd "$CONDA_PREFIX/lib"
ldd ./libgazebo_ros_ray_sensor.so > /tmp/ray-libs.txt
grep -E 'gazebo|boost|not found' /tmp/ray-libs.txt
```

结果：相关 Gazebo、Boost 库均指向 `fastslam_ros` 环境，没有看到缺库。这一步没有发现路径混杂，但不能排除 ABI 不兼容。

复制命令时曾在 grep 正则中意外插入换行，导致输出所有依赖；后来改用短命令和临时文件筛选。

### 第三步：逐层缩小复现范围

每次测试前关闭上一次测试进程，避免连接到已有服务。

| 测试 | 结果与含义 |
| --- | --- |
| `gzserver --verbose` 加载空世界 | 未复现崩溃 |
| 单独加载 `slippery.world` | 未复现崩溃 |
| 另一个终端运行 `gzclient --verbose` | 场景能够显示 |
| 世界加 ROS init、factory、force_system 插件 | 未复现崩溃 |
| 通过 `/spawn_entity` 插入 Burger | 稳定复现互斥锁断言崩溃 |

期间曾把世界路径复制成带换行和空格的字符串，Gazebo 找不到文件并退回 `empty.world`。只有日志明确显示加载 `slippery.world`，才算真正测试了自定义场景。

复现后台启动命令：

```bash
cd ~/sunchongping/fastslam_ws
cd install/turtlebot3_custom_simulation
gzserver --verbose \
  -slibgazebo_ros_init.so \
  -slibgazebo_ros_factory.so \
  -slibgazebo_ros_force_system.so \
  share/turtlebot3_custom_simulation/worlds/slippery.world
```

另一个已激活环境的终端插入机器人：

```bash
cd "$CONDA_PREFIX/share/turtlebot3_gazebo"
ros2 run gazebo_ros spawn_entity.py \
  -entity burger \
  -file models/turtlebot3_burger/model.sdf \
  -z 0.01
```

### 第四步：GDB 定位

系统没有 `coredumpctl`，因此改为直接用 GDB 启动后台，无需为此安装 systemd-coredump。

在上述世界文件所在工作目录执行：

```bash
gdb --args gzserver --verbose \
  -slibgazebo_ros_init.so \
  -slibgazebo_ros_factory.so \
  -slibgazebo_ros_force_system.so \
  share/turtlebot3_custom_simulation/worlds/slippery.world
```

在 `(gdb)` 下输入 `run`，另一个终端生成机器人。崩溃后在 GDB 中逐条执行：

```text
set pagination off
bt
```

关键调用栈：

```text
pthread_mutex_lock
gazebo::transport::Node::Subscribe<gazebo::msgs::LaserScanStamped, ...>
  from libgazebo_ros_ray_sensor.so
gazebo_plugins::GazeboRosRaySensorPrivate::SubscribeGazeboLaserScan()
gazebo::sensors::Sensor::LoadPlugin(...)
gazebo::sensors::Sensor::Init()
gazebo::sensors::RaySensor::Init()
```

因此，最后一条正常日志虽然来自 IMU，但实际崩溃点是雷达插件。随后检查本机库的反汇编，发现上述锁偏移差异。

## 4. 实际修复

没有删除雷达、关闭 `/scan`，也没有覆盖 Conda 原库或批量升降级依赖。

在项目 `.gazebo_compat` 目录中保存源码与独立编译产物：

- 官方 ROS 源码：<https://github.com/ros-simulation/gazebo_ros_pkgs>，标签 `3.9.0`，提交 `ae6e5793a31f5927df89cb58007d2a5eb567baa8`。
- 官方 TBB 头文件：<https://github.com/oneapi-src/oneTBB>，标签 `v2021.13.0`，提交 `1c4c93fc5398c4a1acb3492c02db4699f3048dea`。
- `.gazebo_compat/CMakeLists.txt`：仅编译所需的 ROS 雷达插件，优先使用上述 TBB 头文件；运行时仍使用环境中的库。
- `.gazebo_compat/lib/libgazebo_ros_ray_sensor.so`：修复后的插件。
- `.gazebo_compat/check_simulation.py`：隔离测试脚本。
- `run_simulation.sh`：最初为 custom_simulation 提供的便捷启动脚本。

如需在当前未改变的环境中重新编译，源码已在本地：
```bash
conda activate fastslam_ros
cd ~/sunchongping/fastslam_ws
cmake -S .gazebo_compat -B .gazebo_compat/build \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_POLICY_VERSION_MINIMUM=3.5
cmake --build .gazebo_compat/build -j2
```

### 所有 launch 自动使用修复插件

为避免每个 launch 单独修改，已安装 Conda 激活／退出钩子：

```text
/home/why/miniconda3/envs/fastslam_ros/etc/conda/activate.d/zz_fastslam_ray_compat.sh
/home/why/miniconda3/envs/fastslam_ros/etc/conda/deactivate.d/zz_fastslam_ray_compat.sh
```

其源文件分别保存在项目 `.gazebo_compat/activate.sh` 和 `.gazebo_compat/deactivate.sh`。

激活 `fastslam_ros` 时，钩子把修复插件目录放到 `GAZEBO_PLUGIN_PATH` 和 `LD_LIBRARY_PATH` 的最前面；退出环境时恢复此前的变量值。已检查激活时路径优先级正确、退出后修复路径移除。

常规使用默认雷达插件名称的 launch 无需修改。若其他模型显式写死原插件的绝对路径，或 launch 自行覆盖插件搜索环境变量，则需要另外检查。

## 5. 验证结果与范围

隔离测试使用 `GAZEBO_MASTER_URI=http://127.0.0.1:11385` 和 `ROS_DOMAIN_ID=87`，加载自定义世界和 ROS 系统插件，再通过服务插入原始 Burger 模型。

测试结果：

```text
PASS: server survived 20 seconds after spawn;
received 98 scans, 360 ranges each.
```

测试结束后自动关闭本次测试启动的服务。启动脚本的 shell 语法与 launch 参数解析检查也通过。

这验证了原始崩溃路径已通过，并且雷达数据正常输出。没有据此声称全部 launch、图形窗口、FastSLAM 全流程和长时间运行都已验证；`custom_casa.launch.py` 的完整运行也尚未验证。

## 6. 后续正确启动方式

已有终端需要重新激活一次以加载新钩子：

```bash
conda deactivate
conda activate fastslam_ros
source ~/sunchongping/fastslam_ws/install/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_custom_simulation custom_casa.launch.py
```

其他 launch 只需替换最后一条命令。新终端也需要激活环境并加载工作区。

随后出现过的错误：

```text
Package 'turtlebot3_custom_simulation' not found
searching: ['/home/why/miniconda3/envs/fastslam_ros']
```

这是独立的工作区加载问题，不是雷达修复失效：`conda activate` 提供 ROS 环境及修复插件，`source install/setup.bash` 才把项目自定义包加入搜索路径。

## 7. 保留、升级与回退注意事项

- 保留 `.gazebo_compat` 目录，环境钩子通过绝对路径引用其中的插件。移动项目或重命名环境后，需要同步调整钩子。
- 当前修复针对上述 Gazebo/TBB 组合。升级 Gazebo、TBB 或 ROS 插件后应重新验证，不能保证旧修复插件仍然适用。
- 原 Conda 插件未修改。若将来安装了兼容的软件包组合，可以移除上述两个 `zz_fastslam_ray_compat.sh` 钩子，并在新终端中重新激活环境；使用普通 `ros2 launch` 验证。
- 在当前不兼容的软件包组合下撤销修复，可能重新出现本次崩溃。
