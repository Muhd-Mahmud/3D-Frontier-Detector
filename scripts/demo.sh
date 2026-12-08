#!/usr/bin/env bash
set -e
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
source /opt/ros/jazzy/setup.bash
if [ ! -f install/setup.bash ]; then
  colcon build --symlink-install --packages-select frontier_detector_3d
fi
source install/setup.bash
exec ros2 launch frontier_detector_3d demo.launch.py "$@"
