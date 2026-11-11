#!/usr/bin/env bash
# Open a ROS 2 Humble shell (or run a command) inside the Autoware image,
# joined to the same DDS domain as AWSIM.
#
#   ./dev.sh                     interactive shell
#   ./dev.sh ros2 topic list     one-off command
#
# The image already ships Humble, rclpy, CycloneDDS, colcon and the Autoware
# message packages, so nothing extra has to be installed on the host. Do NOT
# source a host ROS install in the shell that launches Unity.
set -euo pipefail

IMAGE="${CAV_IMAGE:-ghcr.io/autowarefoundation/autoware:latest-humble-runtime-cuda}"
HERE="$(cd "$(dirname "$0")" && pwd)"
DDS_CONFIG="${CYCLONEDDS_CONFIG:-$HOME/cyclonedds.xml}"

[ -f "$DDS_CONFIG" ] || { echo "missing DDS config: $DDS_CONFIG" >&2; exit 1; }

if [ $# -eq 0 ]; then
  TTY=(-it); CMD=(bash)
else
  TTY=(); CMD=(bash -c "$*")
fi

# Run as the host user so build outputs in the mounted workspace stay
# user-owned. HOME/ROS_HOME point into the workspace because that uid has no
# home directory inside the image.
exec docker run --rm "${TTY[@]}" \
  --network host --ipc host \
  --user "$(id -u):$(id -g)" \
  -e HOME=/ws/.home \
  -e ROS_HOME=/ws/.home/.ros \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -e CYCLONEDDS_URI=file:///cyclonedds.xml \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" \
  -v "$DDS_CONFIG":/cyclonedds.xml:ro \
  -v "$HERE":/ws \
  -w /ws \
  --entrypoint bash "$IMAGE" \
  -c 'mkdir -p "$ROS_HOME"
      source /opt/ros/humble/setup.bash
      [ -f /opt/autoware/setup.bash ] && source /opt/autoware/setup.bash
      [ -f /ws/install/setup.bash ] && source /ws/install/setup.bash
      exec "$@"' -- "${CMD[@]}"
