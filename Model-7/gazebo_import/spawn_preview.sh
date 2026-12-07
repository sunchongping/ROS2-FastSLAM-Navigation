#!/usr/bin/env bash
set -euo pipefail
preview_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if ! command -v ros2 >/dev/null; then
  echo '请先 conda activate fastslam_ros，再启动 Gazebo。' >&2
  exit 1
fi
python3 "$preview_dir/prepare_preview.py"
exec ros2 run gazebo_ros spawn_entity.py -entity model7_preview \
  -file "$preview_dir/model7_preview.urdf" -x 0 -y 0 -z 0.15 -timeout 60
