#!/usr/bin/env bash
set -e

ROOT_DIR="/home/aby/nlict/yahboom/obstacle_nav"

rosparam load "${ROOT_DIR}/obstacle_nav.yaml"

python3 "${ROOT_DIR}/lite3_bridge.py" &
BRIDGE_PID=$!

cleanup() {
  kill "${BRIDGE_PID}" 2>/dev/null || true
}
trap cleanup EXIT

sleep 2
python3 "${ROOT_DIR}/depth_obstacle_avoider.py"
