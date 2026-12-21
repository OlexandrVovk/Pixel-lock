#!/usr/bin/env bash
# Bridge the FPV camera (and sim clock) from a running simulation into ROS 2 Jazzy.
# Run in a second terminal while scripts/sim.sh is running:
#
#   scripts/ros_bridge.sh
#
# ROS 2 topics: /fpv/image_raw (sensor_msgs/Image, rgb8, 640x480), /fpv/camera_info, /clock.
# Quick look: ros2 run rqt_image_view rqt_image_view /fpv/image_raw
#
# Deliberately does not source env.sh: ROS uses the system Python, not the simulator's venv.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

# ROS setup scripts reference unset variables; relax -u while sourcing.
set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
set -u

# Run the bridge binary directly instead of `ros2 run`: that wrapper does not forward SIGTERM,
# so stopping it would leave parameter_bridge running.
BRIDGE="$(ros2 pkg prefix ros_gz_bridge)/lib/ros_gz_bridge/parameter_bridge"
exec "$BRIDGE" --ros-args -p config_file:="$ROOT/config/ros_gz_bridge.yaml"
