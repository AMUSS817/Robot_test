# 四足避障任务落地说明

这套代码针对比赛里的“随机 2 个锥桶，自主穿越障碍区”做了一个可直接上机调试的 MVP：

- `move_lite3.py`
  - Lite3 UDP 底层控制与心跳
- `lite3_bridge.py`
  - ROS `/cmd_vel` 到 Lite3 UDP 的安全桥接
- `depth_obstacle_avoider.py`
  - 基于深度图的前向扇区避障状态机
- `obstacle_nav.yaml`
  - 比赛调参入口

## 任务拆解建议

避障任务最稳的做法不是全局建图，而是三层闭环：

1. 感知层
   - 读取深度图
   - 只取机器人前方中下部 ROI，避免天花板和远处背景干扰
   - 计算左/中/右三个扇区最近距离和遮挡比例

2. 决策层
   - 正前方通畅：低速前进
   - 正前方拥堵：先刹停，再选择更空的一侧绕行
   - 绕过后进入恢复态，重新回到中间通道
   - 过近障碍触发急停

3. 执行层
   - `lite3_bridge.py` 做限幅、超时清零、急停锁定
   - 上层节点只发 `/cmd_vel`

## 推荐现场流程

1. 先只启动桥接，确认站立和 `/cmd_vel` 正常。
2. 打开深度相机，确认深度话题存在。
3. 加载 `obstacle_nav.yaml`。
4. 启动 `depth_obstacle_avoider.py`，先把速度降到很小调通。
5. 再逐步增大 `cruise_vx` 和 `avoid_vy`，直到能稳定穿过双桶。

## 运行方式

终端 1:

```bash
roscore
```

终端 2:

```bash
rosparam load /home/aby/nlict/yahboom/obstacle_nav/obstacle_nav.yaml
python3 /home/aby/nlict/yahboom/obstacle_nav/lite3_bridge.py
```

终端 3:

```bash
python3 /home/aby/nlict/yahboom/obstacle_nav/depth_obstacle_avoider.py
```

## 关键调参

- `blocked_depth_m`
  - 前方判定为需要绕障的距离阈值
- `emergency_stop_m`
  - 保命阈值，建议始终保守
- `avoid_time`
  - 每次侧绕持续时间
- `avoid_vy`
  - 侧移速度，过小绕不过去，过大容易漂
- `roi_top_ratio` / `roi_bottom_ratio`
  - 控制观察高度，比赛现场非常关键

## 下一步建议

如果你们现场会贴地面引导线，建议把 `2024_08/angle_cx.py` 的白线对齐逻辑再并进恢复态：

- 绕障阶段只负责“避开”
- 恢复阶段由白线或通道中心重新扶正

这样比单纯深度避障更稳。
