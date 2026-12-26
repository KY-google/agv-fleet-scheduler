# ROS 2 / Nav2 迁移方案

当前系统是零依赖的 Python 仿真，但调度层与执行层之间只通过
「车辆状态上报 / 目标点下发」交互，与 ROS 2 形态一致。迁移时
**调度器代码基本原样保留**，只替换执行层适配器。

## 模块映射

| 当前模块 | ROS 2 对应 | 说明 |
|---|---|---|
| `warehouse.py` 栅格地图 | `map_server` + occupancy grid | 栅格可直接导出为 pgm/yaml 地图 |
| `algorithms.astar` | Nav2 Smac/NavFn 全局规划器 | 或保留 A* 做调度层距离估算 |
| 车辆位置 `agv.pos` | AMCL 位姿 `/amcl_pose`、TF `map→base_link` | 每车独立命名空间 |
| 目标下发 `plan(agv, goal)` | `NavigateToPose` 动作 | 含反馈与取消语义 |
| 车辆状态机 | 行为树 / 状态机节点 | 状态定义可直接沿用 |
| 调度器 `dispatch()` | 独立 ROS 2 节点 `fleet_scheduler` | 订阅各车状态，发布任务分配 |
| 监控大屏 | RViz2 + Web 仪表盘（rosbridge） | 大屏逻辑可复用 |
| 仿真引擎 tick | Gazebo Harmonic 物理仿真 | 差速底盘 + 2D 激光雷达模型 |

## 话题 / 动作设计（草案）

```
# 每台车（命名空间 /agv_1、/agv_2、/agv_3）
/agv_i/amcl_pose            geometry_msgs/PoseWithCovarianceStamped
/agv_i/battery_state        sensor_msgs/BatteryState
/agv_i/navigate_to_pose     nav2_msgs/action/NavigateToPose

# 调度层
/fleet/task_request         自定义消息：取货点、卸货点、优先级
/fleet/task_assignment      自定义消息：任务 id、车辆 id
/fleet/fleet_state          自定义消息：全车状态汇总（喂监控大屏）
```

## 迁移步骤

1. Ubuntu 24.04 + ROS 2 Jazzy，Gazebo 中复刻仓库与差速小车模型；
2. SLAM Toolbox 建图，AMCL 定位，Nav2 单车导航调通；
3. 多车命名空间隔离（TF 前缀、话题前缀），3 车同时导航；
4. 把 `simulation.py` 的调度与交通逻辑抽为 ROS 2 节点，
   输入换成位姿/电量话题，输出换成 NavigateToPose 动作；
5. 交通管理从「格预约」升级为「路段时间窗预约 + 速度控制」；
6. 用同一套实验设计（同任务流、多种子）在 Gazebo 中复测，
   对比栅格仿真结论是否仍然成立。

## 注意事项

- 所有节点统一 `use_sim_time`，否则定位与导航时间基准不一致；
- 膨胀半径、控制器频率按真实车速与通道宽度调，不要照抄默认值；
- 调度层距离估算继续用栅格 A* 即可，不必每轮调用 Nav2 规划服务，
  避免把调度周期拖慢。
