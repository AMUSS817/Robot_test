#!/usr/bin/env bash
set -euo pipefail

# 预选赛第三部分辅助脚本（命令集合）
# 用法:
#   bash part3_ros_basics.sh bag_record
#   bash part3_ros_basics.sh bag_play
#   bash part3_ros_basics.sh overlay_demo

MODE="${1:-}"

if [[ -z "${MODE}" ]]; then
  echo "用法: bash part3_ros_basics.sh [bag_record|bag_play|overlay_demo]"
  exit 1
fi

if [[ "${MODE}" == "bag_record" ]]; then
  echo "[1/3] 启动 turtlesim 与 run 轨迹节点"
  roslaunch prelim_ros_tasks turtlebag_record.launch &
  LAUNCH_PID=$!
  sleep 2

  echo "[2/3] 录制 bag 文件 run.bag（按 Ctrl+C 停止录制）"
  rosbag record -O run /turtle1/cmd_vel /turtle1/pose

  echo "[3/3] 停止 turtlesim"
  kill "${LAUNCH_PID}" || true
  exit 0
fi

if [[ "${MODE}" == "bag_play" ]]; then
  echo "播放 run.bag，请先确保 roscore 与 turtlesim 已启动"
  rosbag play run.bag
  exit 0
fi

if [[ "${MODE}" == "overlay_demo" ]]; then
  cat <<'TXT'
赛题第3部分任务2是“工作空间覆盖”演示，通常流程如下：
1) 创建工作空间 A 与 B；
2) 在 A 中创建目标功能包 ros_tutorials；
3) 在 B 中下载同名源码功能包 ros_tutorials；
4) 通过 source 顺序控制 roscd 的跳转优先级；
5) 终端执行 roscd ros_tutorials，验证进入 /opt 下安装路径。

可直接参考命令：
mkdir -p ~/ws_A/src && cd ~/ws_A/src
catkin_create_pkg ros_tutorials rospy roscpp std_msgs
cd ~/ws_A && catkin_make

mkdir -p ~/ws_B/src && cd ~/ws_B/src
git clone https://github.com/ros/ros_tutorials.git
cd ~/ws_B && catkin_make

source /opt/ros/noetic/setup.bash
roscd ros_tutorials && pwd

建议录屏时按 README 里的步骤手动执行，这样更清晰。
TXT
  exit 0
fi

echo "未知模式: ${MODE}"
exit 2
