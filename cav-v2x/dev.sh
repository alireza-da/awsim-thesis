#!/usr/bin/env bash
# Open a ROS 2 Humble shell (or run a command) inside the Autoware image,
# joined to the same DDS domain as AWSIM.
#
#   ./dev.sh                     interactive shell
#   ./dev.sh ros2 topic list     one-off command
#
# The image is the Autoware runtime image: ROS 2 Humble, rclpy, CycloneDDS,
# colcon and every Autoware message package. It can RUN anything and build
# pure-Python packages, but it cannot compile — its slimming strips all
# headers — so message packages are built by ./build.sh in ros:humble-ros-base.
# Nothing is installed on the host. Do NOT source a host ROS install in the
# shell that launches Unity.
set -euo pipefail

IMAGE="${CAV_IMAGE:-ghcr.io/autowarefoundation/autoware:latest-humble-runtime-cuda}"
HERE="$(cd "$(dirname "$0")" && pwd)"
DDS_CONFIG="${CYCLONEDDS_CONFIG:-$HOME/cyclonedds.xml}"

[ -f "$DDS_CONFIG" ] || { echo "missing DDS config: $DDS_CONFIG" >&2; exit 1; }

# The Autoware map (lanelet2 + point cloud) appears read-only at /map.
MAP_DIR="${CAV_MAP_DIR:-$HOME/autoware_data/maps/Shinjuku-Map/map}"
MAP_MOUNT=()
[ -d "$MAP_DIR" ] && MAP_MOUNT=(-v "$MAP_DIR":/map:ro)

if [ $# -eq 0 ]; then
  TTY=(-it); CMD=(bash)
else
  TTY=(); CMD=(bash -c "$*")
fi

# Run as the host user so build outputs in the mounted workspace stay
# user-owned. HOME/ROS_HOME point into the workspace because that uid has no
# home directory inside the image.
# Clean shutdown on `docker stop`: --init puts tini at PID 1 to forward the
# signal, and SIGINT (what Ctrl-C sends) is the one ros2 launch shuts down on
# gracefully. Without both, ros2 launch is either SIGKILLed after 10 s (no
# --init) or torn down by SIGTERM (no --stop-signal), and rosbag2 never writes
# metadata.yaml. Recover such a bag with `ros2 bag reindex -s sqlite3 <dir>`.
exec docker run --rm --init --stop-signal SIGINT --stop-timeout 30 "${TTY[@]}" \
  --network host --ipc host \
  --user "$(id -u):$(id -g)" \
  -e HOME=/ws/.home \
  -e ROS_HOME=/ws/.home/.ros \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -e CYCLONEDDS_URI=file:///cyclonedds.xml \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" \
  -v "$DDS_CONFIG":/cyclonedds.xml:ro \
  "${MAP_MOUNT[@]}" \
  -v "$HERE":/ws \
  -w /ws \
  --entrypoint bash "$IMAGE" \
  -c 'mkdir -p "$ROS_HOME"
      source /opt/ros/humble/setup.bash
      [ -f /opt/autoware/setup.bash ] && source /opt/autoware/setup.bash
      [ -f /ws/install/setup.bash ] && source /ws/install/setup.bash
      exec "$@"' -- "${CMD[@]}"
