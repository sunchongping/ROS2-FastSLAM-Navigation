#!/usr/bin/env bash
set -e
model7_ws="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ "${CONDA_DEFAULT_ENV:-}" != fastslam_ros ]]; then
  source /home/why/miniconda3/etc/profile.d/conda.sh
  conda activate fastslam_ros
fi
source "$model7_ws/install/setup.bash"
exec ros2 launch model7_sim sim.launch.py "$@"
