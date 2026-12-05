import random
from copy import deepcopy
import numpy as np
from slam_utils.resampling import systematic_resample


class particle:
    """AMCL 单个粒子（一条"机器人可能在哪"的假设）

    每个粒子存 (x, y, θ) 位姿 + 权重，RobotFunctions 管理 N 个这样的粒子。
    类比：FastSLAM C++ 里的 GridParticle，但这个类不带 grid（定位地图固定）。
    """

    def __init__(self):
        """构造一个随机粒子：位姿在 [(-1,-1)~(1,1), 朝向随机] 范围均匀分布，权重初始 1.0。

        注意：这里用 random.* 随机初始化，但定位节点在 set_initial_pose() 里会把所有粒子
        重置到指定初始位姿附近——所以这批随机值在正常定位流程中基本被覆盖掉。
        """
        self.x = (random.random() - 0.5) * 2
        self.y = (random.random() - 0.5) * 2
        self.orientation = random.uniform(-np.pi, np.pi)
        self.weight = 1.0

    def set(self, new_x, new_y, new_orientation):
        """设置粒子位姿（float 强类型化）。

        被 move_odom() 和 set_pose_estimate() 调用来更新粒子位姿，单独抽出来是因为 Thrun 模型
        算完新位姿后统一走这里赋值，避免重复写三行 self.x = ...。
        """
        self.x = float(new_x)
        self.y = float(new_y)
        self.orientation = float(new_orientation)

    def move_odom(self, odom, noise):
        """带 Thrun 噪声的运动预测：粒子沿 motion delta 加噪漂移

        Args:
            odom: dict，motion delta，键为 {"r1": dr1, "t": dt, "r2": dr2}，
                  来自 LocalizationModule.handle_odometry() 对 /calc_odom 做差
            noise: tuple/list，[a1, a2, a3, a4]，Thrun 噪声模型四个参数，
                   和 FastSLAM C++ 层 noise 参数含义一致

        算法：弧-线-弧运动学模型，每段 motion 都按 std = a×|motion| + a×|motion| 加高斯噪声。
        三个独立高斯采样：dr1、dt、dr2 各自有自己的噪声标准差（和建图 C++ GridParticle.move_odom 完全一致）。

        输出：原地更新 self.x, self.y, self.orientation。
        """
        x, y, theta = self.x, self.y, self.orientation
        delta_r1, delta_r2, delta_tr = odom["r1"], odom["r2"], odom["t"]
        alfa1, alfa2, alfa3, alfa4 = noise[0], noise[1], noise[2], noise[3]

        # Thrun 噪声：dr1 和 dr2 的噪声依赖自身幅值和 dt 幅值
        delta_r1_hat = delta_r1 + np.random.normal(
            0, alfa1 * np.abs(delta_r1) + alfa2 * np.abs(delta_tr)
        )
        delta_tr_hat = delta_tr + np.random.normal(
            0, alfa3 * np.abs(delta_tr) + alfa4 * (np.abs(delta_r1) + np.abs(delta_r2))
        )
        delta_r2_hat = delta_r2 + np.random.normal(
            0, alfa1 * np.abs(delta_r2) + alfa2 * np.abs(delta_tr)
        )

        # 弧-线-弧运动学：先转 dr1_hat，直行 dt_hat，再转 dr2_hat
        x_new = x + delta_tr_hat * np.cos(theta + delta_r1_hat)
        y_new = y + delta_tr_hat * np.sin(theta + delta_r1_hat)
        theta_new = theta + delta_r1_hat + delta_r2_hat

        self.set(x_new, y_new, theta_new)

    def set_weight(self, weight):
        """设置粒子权重。当前代码没被显式调用（update_particles 直接写 self.particles[i].weight = weight），
        保留是为了 API 完整性。"""
        self.weight = float(weight)


class RobotFunctions:
    """AMCL 粒子滤波器核心操作类——管理 N 个 particle，四步对应粒子滤波器四步：

    1. move_particles()    → 预测：所有粒子加噪漂移（对应 FastSLAM C++ predict）
    2. update_particles()  → 更新：Likelihood Field 算权重 + 系统重采样（对应 FastSLAM C++ update_grid_and_weight + resample）
    3. get_selected_state()→ 融合：加权平均 pose + sin/cos 圆均值角度（对应 FastSLAM C++ process_scan 里的融合）
    4. scan_refererence()  → 工具：激光射线坐标变换（Likelihood Field 匹配的前置步骤）

    和 FastSLAM C++ FastSlamCore 的关键区别：
    · 地图：这里固定一张 Likelihood Field（高斯距离场），FastSLAM 每个粒子一张独立 grid
    · 激光模型：这里是 Likelihood Field（只查射线终点一个格子），FastSLAM 是 Beam Model（沿途 ray casting）
    · 重采样触发：这里每帧 scan 后都重采样，标准 AMCL 是权重方差超阈值才重采样
    · 粒子数：这里固定 500，标准 AMCL 有 KLD 自适应增减
    """

    def __init__(self, num_particles, motion_noise, angle_offset):
        """造 RobotFunctions 对象 + 初始化粒子数组

        Args:
            num_particles: 粒子数量，config 写死 500（无 AMCL 自适应增减）
            motion_noise: [a1, a2, a3, a4]，Thrun 噪声模型参数，传给每个 particle.move_odom()
            angle_offset: 激光雷达相对机器人朝向的安装偏角（弧度），scan_refererence() 用它修正激光 scan 角度
        """
        self.num_particles = int(num_particles) if num_particles else 0
        self.motion_noise = motion_noise
        self.angle_offset = angle_offset
        self.particles = []
        self.weights = np.array([])

        if self.num_particles > 0:
            for _ in range(self.num_particles):
                self.particles.append(particle())

            self.weights = np.ones(self.num_particles) / self.num_particles

    def get_weights(self):
        """返回当前所有权重的 numpy 数组（update_particles 重采样前的权重）。"""
        return self.weights

    def get_particle_states(self):
        """把所有粒子的 (x, y, orientation) 抽成一个 numpy 数组 shape=(N, 3)。
        get_selected_state() 和 consume_visualization()（PointCloud2）都用它。"""
        samples = np.array([[p.x, p.y, p.orientation] for p in self.particles])
        return samples

    def move_particles(self, deltas):
        """Step 1 - 预测：循环调所有 particle.move_odom(deltas, noise)，原地更新每个粒子位姿。
        被 LocalizationModule.handle_odometry() 每帧 Odometry 调用一次。"""
        for part in self.particles:
            part.move_odom(deltas, self.motion_noise)

    def get_selected_state(self):
        """Step 3 - 融合：把所有粒子按权重加权平均成单个 (x_hat, y_hat, θ_hat) 位姿估计

        · x, y：普通加权平均 np.average(ws)
        · θ：加权 sin/cos 圆均值 atan2(Σw·sinθ, Σw·cosθ)，避免角度环形（π 和 -π 是同一个方向）

        和 FastSLAM C++ process_scan 里 best_fused_ 的融合逻辑完全一致。
        输出：[x, y, theta] 列表，θ 已 wrap 到 (-π, π]。
        """
        xs, ys, thetas = zip(*self.get_particle_states())
        weights = self.get_weights()
        xs, ys, thetas, weights = (
            np.asarray(xs),
            np.asarray(ys),
            np.asarray(thetas),
            np.asarray(weights),
        )

        wsum = np.sum(weights)
        w_normalized = weights / wsum

        x_hat = np.average(xs, weights=w_normalized)
        y_hat = np.average(ys, weights=w_normalized)

        # 角度圆均值：不能直接加权平均（比如 π 和 -π 的平均会算出 0，但实际是同一个方向）
        sin_sum = np.sum(w_normalized * np.sin(thetas))
        cos_sum = np.sum(w_normalized * np.cos(thetas))
        theta_hat = np.arctan2(sin_sum, cos_sum)
        theta_hat = (theta_hat + np.pi) % (2 * np.pi) - np.pi

        return [float(x_hat), float(y_hat), float(theta_hat)]

    def update_particles(self, data, map_data, grid):
        """Step 2 - 更新：Likelihood Field 算每个粒子的权重 → 系统重采样 → 权重重置

        Args:
            data: sensor_msgs/LaserScan，当前帧激光扫描
            map_data: nav_msgs/OccupancyGrid，已转好的 Likelihood Field（高斯距离场）
            grid: np.ndarray，map_data reshape 后的 2D 数组 shape=(H, W)，直接查 likelihood

        流程：
        1) 对每个粒子，假设它是机器人真实位姿 → 把所有激光射线终点从激光坐标 → 机器人坐标 → 地图坐标
        2) 射线终点坐标 → 格子下标 → 查 Likelihood Field → 所有射线终点的 likelihood 取平均 = 该粒子权重
        3) systematic_resample(weights) 系统重采样（等间距抽样点 + 累积权重查找）
        4) deepcopy 被选中的粒子 + 所有粒子权重重置 1/N

        和建图 FastSLAM C++ update_grid_and_weight 的关键区别：
        · 这里只查射线终点一个格子（Likelihood Field），Beam Model 是 ray casting 沿途查
        · 这里地图固定不更新，FastSLAM 每个粒子独立维护一张 grid 边匹配边更新
        · 这里每帧 scan 后都重采样，标准 AMCL 是权重方差超阈值才重采样
        """
        weights = np.zeros(len(self.particles))
        res = map_data.info.resolution  # 地图分辨率 (米/格)，0.065
        ox = map_data.info.origin.position.x  # 地图原点 x (米)，-6.5
        oy = map_data.info.origin.position.y  # 地图原点 y (米)，-6.5

        # Step 1-2: 循环 500 个粒子，每个粒子用 Likelihood Field 算权重
        for i in range(len(self.particles)):
            particle_inst = self.particles[i]
            # 把所有激光射线终点从激光坐标 → 机器人坐标 → 地图坐标（numpy 批量运算，一次转完所有射线）
            xs, ys = self.scan_refererence(
                ranges=np.asarray(data.ranges),
                range_min=data.range_min,
                range_max=data.range_max,
                angle_min=data.angle_min,
                angle_increment=data.angle_increment,
                last_odom=[particle_inst.x, particle_inst.y, particle_inst.orientation],
            )

            # 连续世界坐标 → 离散格子下标
            ix = np.floor((xs - ox) / res).astype(int)
            iy = np.floor((ys - oy) / res).astype(int)
            # 只保留落在地图边界内的射线终点
            inside_mask = (
                (ix >= 0) & (ix < grid.shape[1]) & (iy >= 0) & (iy < grid.shape[0])
            )

            # 查 Likelihood Field：射线终点格子的似然值，取平均作为该粒子权重
            likelihood_values = grid[iy[inside_mask], ix[inside_mask]]
            if likelihood_values.size == 0:
                weight = 0  # 所有射线终点都在地图外 → 该粒子是错的
            else:
                weight = float(np.mean(likelihood_values))
            weights[i] = weight
            self.particles[i].weight = weight

        # Step 3: 系统重采样（Systematic Resampling）——等间距抽样点 + 累积权重查找
        # 和 FastSLAM C++ FastSlamCore.resample 算法完全一致
        idxs = systematic_resample(weights)
        # 用新粒子数组替换旧数组：deepcopy 确保新旧粒子解耦（重采样后可能同一个粒子被抽多次）
        self.particles = [deepcopy(self.particles[j]) for j in idxs]

        # Step 4: 重采样后所有粒子权重重置为 1/N——"生来平等"，下次 scan 重新算权重
        for particles in self.particles:
            particles.weight = 1.0 / len(self.particles)

    def scan_refererence(
        self, ranges, range_min, range_max, angle_min, angle_increment, last_odom
    ):
        """坐标变换工具：把激光 scan 的射线终点从激光坐标系 → 机器人坐标系 → 地图坐标系

        Args:
            ranges: np.ndarray，激光测距值数组
            range_min/max: 传感器有效量程，超出范围的射线被过滤掉
            angle_min/increment: 射线起始角和角度间隔，用来算每条射线的方向角
            last_odom: [x, y, theta]，粒子位姿（假设这就是机器人真实位置）

        返回:
            points_map: [x_global_array, y_global_array]，射线终点在地图坐标系下的坐标列表

        变换链（齐次坐标 3×3 矩阵乘法，numpy 批量一次转完所有射线）：
            激光坐标系 ──lidar_robot_transformation──▶ 机器人坐标系
                                 ──robot_global_transformation──▶ 地图坐标系

        是 update_particles() 里 Likelihood Field 匹配的前置步骤——先把射线终点转到地图坐标，
        再查 Likelihood Field 格子算似然权重。
        """

        # 1) 算每条射线的方向角 = angle_min + index × angle_increment
        angles = angle_min + np.arange(len(ranges)) * angle_increment
        # 2) 过滤掉超出有效量程的射线
        valid_ranges_mask = (ranges >= range_min) & (ranges <= range_max)

        ranges = ranges[valid_ranges_mask]
        angles = angles[valid_ranges_mask]

        tx, ty, theta_robot = last_odom
        lidar_theta = self.angle_offset  # 激光雷达安装偏角（通常 = 0）

        # 3) 构造两个齐次变换矩阵
        # lidar_robot_transformation: 激光坐标系 → 机器人坐标系（纯旋转，因为激光装在机器人中心）
        lidar_robot_transformation = np.array(
            [
                [np.cos(lidar_theta), -np.sin(lidar_theta), 0],
                [np.sin(lidar_theta), np.cos(lidar_theta), 0],
                [0, 0, 1],
            ]
        )

        # robot_global_transformation: 机器人坐标系 → 地图坐标系（旋转 + 平移 tx, ty）
        robot_global_transformation = np.array(
            [
                [np.cos(theta_robot), -np.sin(theta_robot), tx],
                [np.sin(theta_robot), np.cos(theta_robot), ty],
                [0, 0, 1],
            ]
        )

        # 4) 把射线从极坐标 (r, θ) 转成激光坐标系下的笛卡尔坐标 (x, y, 1)——齐次坐标方便矩阵乘法
        x_scans = ranges * np.cos(angles)
        y_scans = ranges * np.sin(angles)
        homogeneous_points_lidar = np.vstack([x_scans, y_scans, np.ones_like(y_scans)])

        # 5) 两次矩阵乘法：激光 → 机器人 → 地图
        robot_points = lidar_robot_transformation @ homogeneous_points_lidar
        global_points = robot_global_transformation @ robot_points

        points_map = [global_points[0, :], global_points[1, :]]

        return points_map
