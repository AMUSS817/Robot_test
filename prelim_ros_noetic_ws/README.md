# 2026 预选赛 ROS 代码（Noetic）

本目录是独立于你现有工程的预选赛 ROS 代码区，不会影响你工作区里其它 ROS 文件。

## 目录结构

- `src/prelim_ros_tasks/srv/CityInfo.srv`：第2部分 Service 自定义接口
- `src/prelim_ros_tasks/scripts/city_info_server.py`：第2部分服务端
- `src/prelim_ros_tasks/scripts/city_info_client.py`：第2部分客户端
- `src/prelim_ros_tasks/scripts/turtle_run_driver.py`：第3部分任务1，乌龟 run 轨迹
- `src/prelim_ros_tasks/scripts/part3_ros_basics.sh`：第3部分命令辅助
- `src/prelim_ros_tasks/worlds/four_walls.world`：第4部分任务1四面墙环境
- `src/prelim_ros_tasks/worlds/four_walls_with_objects.world`：第4部分任务2加两个物体环境
- `src/prelim_ros_tasks/scripts/auto_map_save.py`：第4部分任务2自动存图
- `src/prelim_ros_tasks/scripts/draw_ma_nav.py`：第4部分任务3“马”字轨迹导航
- `src/prelim_ros_tasks/launch/part2_service.launch`
- `src/prelim_ros_tasks/launch/turtlebag_record.launch`
- `src/prelim_ros_tasks/launch/part4_task1_mapping.launch`
- `src/prelim_ros_tasks/launch/part4_task2_mapping_save.launch`
- `src/prelim_ros_tasks/launch/part4_task3_nav_ma.launch`

## 在 Ubuntu 20.04 + ROS Noetic 编译

```bash
cd ~/prelim_ros_noetic_ws
catkin_make
source devel/setup.bash
```

## 第2部分：Service 通信题

1) 启动服务端

```bash
roslaunch prelim_ros_tasks part2_service.launch
```

2) 测试 `rosservice call`（评分项任务1）

```bash
rosservice call /city_info_query "city: '广州'"
```

3) 测试客户端（评分项任务2）

```bash
rosrun prelim_ros_tasks city_info_client.py 杭州
```

## 第3部分：ROS 基础操作

### 任务1：乌龟 run 轨迹 + bag

```bash
roscore
# 新终端
source ~/prelim_ros_noetic_ws/devel/setup.bash
bash ~/prelim_ros_noetic_ws/src/prelim_ros_tasks/scripts/part3_ros_basics.sh bag_record
```

录制完成后播放：

```bash
rosrun turtlesim turtlesim_node
# 新终端
rosbag play run.bag
```

### 任务2：工作空间覆盖

已确认目标功能包名是 `ros_tutorials`。  
下面是一个可录屏的标准演示流程（A/B工作空间名可自定义）：

```bash
# 1) 准备工作空间A
mkdir -p ~/ws_A/src
cd ~/ws_A/src
catkin_create_pkg ros_tutorials rospy roscpp std_msgs
cd ~/ws_A && catkin_make

# 2) 准备工作空间B（源码下载同名包）
mkdir -p ~/ws_B/src
cd ~/ws_B/src
git clone https://github.com/ros/ros_tutorials.git
cd ~/ws_B && catkin_make

# 3) 仅source /opt，验证 roscd 进入 /opt 路径
source /opt/ros/noetic/setup.bash
roscd ros_tutorials
pwd
```

如果你需要先看脚本提示：

```bash
bash ~/prelim_ros_noetic_ws/src/prelim_ros_tasks/scripts/part3_ros_basics.sh overlay_demo
```

## 第4部分：建图与导航

### 任务1：四面墙环境建图并保存

```bash
export TURTLEBOT3_MODEL=burger
roslaunch prelim_ros_tasks part4_task1_mapping.launch
```

另开终端保存图：

```bash
rosrun map_server map_saver -f ~/prelim_ros_noetic_ws/src/prelim_ros_tasks/maps/task1_map
```

### 任务2：加物体环境 + launch 自动保存地图

```bash
export TURTLEBOT3_MODEL=burger
roslaunch prelim_ros_tasks part4_task2_mapping_save.launch
```

默认会自动保存到：

- `~/prelim_ros_noetic_ws/src/prelim_ros_tasks/maps/task2_map.yaml`
- `~/prelim_ros_noetic_ws/src/prelim_ros_tasks/maps/task2_map.pgm`

### 任务3：基于任务1地图，导航“马”字轨迹

```bash
export TURTLEBOT3_MODEL=burger
roslaunch prelim_ros_tasks part4_task3_nav_ma.launch
```

可选参数：

```bash
roslaunch prelim_ros_tasks part4_task3_nav_ma.launch start_x:=0.2 start_y:=0.1 scale:=0.8
```

## 你现在还没装虚拟机时，可用的临时调试工具

1) 语法静态检查：  
`python3 -m py_compile src/prelim_ros_tasks/scripts/*.py`

2) 纯逻辑联调（不依赖 Gazebo）：  
先跑 `roscore`，再跑第2部分 Service 服务端/客户端，确认通信逻辑和中文输出。

3) 容器临时环境（推荐，接近最终 Noetic）：
- Docker 镜像：`osrf/ros:noetic-desktop-full`
- 在容器里挂载本目录，执行 `catkin_make` 与 `roslaunch`
- 可先完成编译和大部分节点级调试，再切到比赛虚拟机做最终录屏
- 已提供脚本：`tools/run_noetic_docker.sh`

4) 低成本轨迹调试：  
先用 `turtlesim + rosbag` 完成第3部分轨迹录制与回放，能提前验证录屏流程。
