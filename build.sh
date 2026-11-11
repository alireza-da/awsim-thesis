#!/usr/bin/env bash
# Build the workspace in two stages.
#
#   ./build.sh            build everything
#   ./build.sh --clean    wipe build/ install/ log/ first
#
# 1. Message packages (cav_v2x_msgs) compile C/C++ type support, so they are
#    built in ros:humble-ros-base, which has full ROS headers and a compiler.
#    The Autoware runtime image strips every header (/opt/ros/humble/include
#    is empty) and its GCC backends, so it cannot build messages.
# 2. Python packages (cav_v2x) need no compiler and are built in the same
#    Autoware runtime image they run in, via ./dev.sh.
#
# Both images are ROS 2 Humble on Ubuntu 22.04 / Python 3.10, so the
# generated libraries only depend on core rosidl libraries both provide.
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
MSG_IMAGE="${CAV_MSG_IMAGE:-ros:humble-ros-base}"
MSG_PACKAGES=(cav_v2x_msgs)

if [ "${1:-}" = "--clean" ]; then
  rm -rf "$HERE/build" "$HERE/install" "$HERE/log"
fi

echo "== [1/2] message packages in $MSG_IMAGE"
docker run --rm \
  --user "$(id -u):$(id -g)" -e HOME=/ws/.home \
  -v "$HERE":/ws -w /ws \
  "$MSG_IMAGE" \
  bash -c 'mkdir -p "$HOME" && source /opt/ros/humble/setup.bash &&
           colcon build --packages-select '"${MSG_PACKAGES[*]}"' --event-handlers console_cohesion-'

echo "== [2/2] python packages in the runtime image"
"$HERE/dev.sh" "colcon build --symlink-install --packages-skip ${MSG_PACKAGES[*]}"
