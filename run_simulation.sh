#!/usr/bin/env bash
# Start the simulation with the workspace's ABI-compatible ray sensor plugin.
set -e
simulation_ws="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ "${CONDA_DEFAULT_ENV:-}" != fastslam_ros ]]; then
  source /home/why/miniconda3/etc/profile.d/conda.sh
  conda activate fastslam_ros
fi
source "$simulation_ws/install/setup.bash"
compat_lib="$simulation_ws/.gazebo_compat/lib"
if [[ ! -f "$compat_lib/libgazebo_ros_ray_sensor.so" ]]; then
  echo "Missing compatibility plugin: $compat_lib/libgazebo_ros_ray_sensor.so" >&2
  exit 1
fi
export GAZEBO_PLUGIN_PATH="$compat_lib${GAZEBO_PLUGIN_PATH:+:$GAZEBO_PLUGIN_PATH}"
export LD_LIBRARY_PATH="$compat_lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export TURTLEBOT3_MODEL=burger
exec ros2 launch turtlebot3_custom_simulation custom_simulation.launch.py "$@"
