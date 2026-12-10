# 分用途导航配置

局部代价图通过 Nav2 `StaticLayer` 融合 `/map` 与实时雷达、深度和同伴障碍，随后统一膨胀。静态层位于传感器层之前，传感器层使用最大代价合并，清除射线不会擦除静态墙体。恢复候选筛选、占据脱困及其完成判定共用该融合代价图；`unchecked` 仍按指定动作执行。RPP 的局部碰撞预测也使用该融合结果。入口为 `nav2_common.yaml` 的 `local_costmap.local_costmap.ros__parameters`。

`nav2_common.yaml` 的 `navigation_launch.ros__parameters.optional_servers` 控制附加服务，默认为空。当前建图、搜寻、救援和单点运动测试只加载控制、规划、行为、BT 导航、速度平滑和碰撞监控服务。需要额外 Action 时可加入 `smoother_server`、`waypoint_follower`、`route_server`、`docking_server`，生命周期管理器同步管理实际加载的服务。修改后下次启动生效。

同一区块的 `use_composition: true` 默认让每台车的 Nav2 服务和生命周期管理器运行在一个 `nav2_container` 进程中，各组件使用独立执行器；`use_intra_process_comms: true` 启用容器内部通信。车辆间仍使用独立进程，外部 Action、话题及命名空间保持不变。将 `use_composition` 改为 `false` 可恢复每服务一个进程，便于排查崩溃。

RViz 默认不订阅 RGB、深度图及深度点云；在 Displays 中勾选对应车辆的显示项即可临时启用。RGB、深度及雷达显示采用 Best Effort、队列深度 1，地图保留原有可靠性和持久性设置。永久显示默认值位于 `src/edgeai_exploration/rviz/exploration.rviz`；启动时按车队生成配置。关闭显示不影响机器人侧的检测、定位或深度避障，也不保证传感器停止生成数据。

各入口使用独立规划器、控制器和到点检查器实例，配置位于`src/edgeai_navigation/config/navigation_tasks/`。公共控制器/规划器文件提供默认值，各任务文件只写需要覆盖的参数；公共速度平滑器仍是底盘速度边界。

| 文件 | NavigateToPose Action入口 | 用途 |
|---|---|---|
| `position.yaml` | `/robotN/navigate_to_pose` | 普通点、换位 |
| `frontier.yaml` | `/robotN/navigation/assigned_frontier_to_pose` | 前沿 |
| `heading.yaml` | `/robotN/navigation/heading_to_pose` | 指定朝向 |
| `rescue.yaml` | `/robotN/navigation/rescue_to_pose` | 单机救援救援导航 |
| `cooperative.yaml` | `/robotN/navigation/cooperative_to_pose` | 协作救援救援导航 |

`robotN`为本轮配置的机器人名称，单机也使用`robot1`。旧`exploration/navigate_to_pose`入口已删除，探索器不直接导航。入口负责选择策略，权限节点仍负责唯一执行槽、取消和交接。单机和协作救援执行器分别调用各自入口。救援派发不再执行停车点预规划，导航与恢复由各车 Nav2 行为树负责。

例如仅调整协作救援：

```yaml
require_heading: true
controller:
  allow_reversing: false
  desired_linear_vel: 0.25
  reverse_velocity_limit: 0.10
planner:
  allow_reverse_expansion: true
  rotation_penalty: 3.0
shim:
  angular_dist_threshold: 1.57
goal_checker:
  xy_goal_tolerance: 0.08
  yaw_goal_tolerance: 0.20
```

RPP 的 `controller.allow_reversing` 与 Lattice 的 `planner.allow_reverse_expansion` 独立覆盖。省略时分别继承 `rpp_controller.yaml` 和 `smac_lattice.yaml`。Shim 使用 `rotation_shim.yaml` 的默认参数，任务可以用 `shim` 覆盖。普通到点和前沿还可用顶层 `align_start_with_shim` 切换起步对齐。

修改后重启。实际实例可在会话`nav2-runtime.yaml`中查找`GridBasedCooperative`、`FollowPathCooperative`、`cooperative_goal_checker`，固定导航树位于`goal-policy-trees/`。

恢复动作的 TF 容忍值统一在 `nav2_common.yaml` → `behavior_server.ros__parameters`：
`recovery_tf_max_age_s`（滞后，默认2秒）、`recovery_tf_future_tolerance_s`（时间戳超前，默认0.5秒）、
`recovery_tf_wait_timeout_s`（墙钟等待上限，默认3秒）。普通占据逃脱、各任务树的恢复选动作共用这些值。
unchecked 可单独覆盖：`recovery_unchecked_tf_max_age_s: 5.0`、
`recovery_unchecked_tf_future_tolerance_s: 1.0`、`recovery_unchecked_tf_wait_timeout_s: 5.0`。
省略 unchecked 覆盖时继承普通值；unchecked 仍仅允许在仿真中执行。
逃脱启动及执行期间短暂缺失 TF 时停车等待，恢复后继续；持续缺失则失败并记录具体原因。
动作原有总超时仍有效，地图时效和碰撞筛选不受这些参数影响。

`recovery_actions.yaml` 的 `no_progress_timeout_s`（默认1.5秒ROS时间）和
`no_progress_distance_m`（默认0.005米）控制普通平移恢复的无进展切换。
持续没有达到该位移时取消当前动作，再尝试下一个候选；同方向较小幅度仍保留。
`retry_progress_m`（默认0.03米）控制实际移动后允许重新尝试相同动作的位置间距。
占据逃脱与 unchecked 仍使用 `behavior_server` 的 `recovery_no_progress_timeout_s` 及各自总时限。

救援位姿、末端修正与停留参数在任务包的 `cooperative_rescue.yaml` 和 `single_rescue.yaml`，场地清单提供场地专用判据。
