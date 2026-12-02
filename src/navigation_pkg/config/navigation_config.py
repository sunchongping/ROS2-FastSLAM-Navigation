CONFIG = {
    "robot": {
        "angle_offset": 0.0,
    },
    "map": {
        "topic": "/static_map",
        "frame_id": "map",
        "map_file_name": "maps/high_res.pkl",
        "publish_loaded_map": True,
        "publish_period_sec": 1.0,
    },
    "topics": {
        "initial_pose": "/initialpose",
        "goal_pose": "/goal_pose",
        "odom": "/calc_odom",
        "cmd_vel": "/cmd_vel",
        "path": "/planned_path",
        "map": "/static_map",
        "scan": "/scan",
        "particles": "/particle_cloud",
        "pose_estimate": "/particle_pose",
    },
    "localization": {
        "num_particles": 500,
        "motion_noise": [0.2, 0.2, 0.02, 0.02],
        "likelihood_sigma_scale": 6.0,
    },
    "planning": {
        "occupancy_threshold": 30,
        "goal_tolerance": 0.15,
        "upsample_factor": 2,
    },
    "obstacle": {
        "replan_period_sec": 1.0,
        "decay_per_sec": 0.1,
    },
    "control": {
        "lookahead_dist": 0.3,
        "max_linear": 0.1,
        "max_angular": 1.5,
        "slowdown_min_distance": 0.3,
        "slowdown_max_distance": 1.0,
        "slowdown_min_scale": 0.5,
    },
    "timing": {
        "update_rate_hz": 10.0,
        "likelihood_publish_period_sec": 1.0,
    },
}
