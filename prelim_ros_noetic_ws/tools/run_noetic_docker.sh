#!/usr/bin/env bash
set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

docker run --rm -it \
  --name prelim_ros_noetic_debug \
  --net=host \
  -e ROS_MASTER_URI=http://127.0.0.1:11311 \
  -e ROS_IP=127.0.0.1 \
  -v "${WS_DIR}:/root/prelim_ros_noetic_ws" \
  osrf/ros:noetic-desktop-full \
  bash -lc "cd /root/prelim_ros_noetic_ws && apt-get update && rosdep update || true; bash"
