# 巡检路径规划框架

这套框架只负责“巡检阶段怎么走”，不负责识别本身。

## 目标

把巡检任务拆成一系列稳定的观测位：

- 到入口点
- 到第 1 个观测位
- 到第 2 个观测位
- 到第 3 个观测位
- 到第 4 个观测位
- 每到一点后等待识别模块返回结果

## 文件说明

- `inspection_mission.py`
  - 巡检状态机主节点
- `inspection_waypoints.yaml`
  - 巡检观测位配置
- `mock_inspection_result.py`
  - 没有识别模块时，用它模拟返回结果
- `run_inspection_nav.sh`
  - 简单启动脚本

## 状态机

- `READY`
  - 等待自动启动或外部发开始信号
- `MOVE_TO_WAYPOINT`
  - 前往当前 waypoint
- `SETTLE`
  - 到点后停稳
- `WAIT_INSPECTION`
  - 发布巡检请求，等待识别结果
- `LOCAL_SCAN`
  - 识别失败后做一次小角度扫描再重试
- `MISSION_DONE`
  - 全部 waypoint 完成

## 识别接口

规划节点会发：

- `/inspection_mission/inspection_request`
  - 内容是 waypoint 名字，例如 `cabinet_left`

识别节点需要回：

- `/inspection_mission/inspection_result`
  - `OK`
  - `RETRY`
  - `FAIL:reason`

## 两种运行模式

### 1. Open-loop 模式

默认就是这个模式，不依赖 odom。

每个 waypoint 里写一串动作：

```yaml
open_loop:
  - {duration: 1.8, vx: 0.14, vy: 0.0, wz: 0.0}
  - {duration: 1.2, vx: 0.0, vy: 0.10, wz: 0.0}
```

适合你们现在还没把定位链路打通的时候先开发流程。

### 2. Odom 模式

如果后面有：

- IMU 融合 odom
- 视觉里程计 odom
- ORB_SLAM2 / VIO

可以把 `~use_odom` 设成 `true`，节点会按 `x/y/yaw_deg` 闭环走到 waypoint。

## 运行示例

终端 1:

```bash
roscore
```

终端 2:

```bash
python3 /home/aby/nlict/yahboom/inspection_nav/inspection_mission.py
```

终端 3:

```bash
python3 /home/aby/nlict/yahboom/inspection_nav/mock_inspection_result.py
```

## 建议你下一步怎么用

1. 先把巡检区人工抽象成 4 个观测位。
2. 先用 `open_loop` 写出能到位的大致动作。
3. 后面有 odom 了再切换成闭环 waypoint。
4. 再把你们真实识别节点接到 `inspection_request/result` 这两个话题上。

## 这套框架刻意没做的事情

- 没有绑定具体识别模型
- 没有绑定具体地图
- 没有做抓取规划

这样后面更容易接你们自己的识别和搬运逻辑。
