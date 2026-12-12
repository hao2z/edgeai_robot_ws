# 导航调参入口

| 要调整的内容 | 文件 |
|---|---|
| 地图、车身、进展/到点检查、恢复、速度平滑、备选AMCL定位 | `nav2_common.yaml` |
| 深度相机局部障碍开关、限频、采样、高度与距离过滤 | `depth_obstacles.yaml` |
| DWB速度、轨迹采样、评分权重、Rotation Shim | `dwb_controller.yaml` |
| RPP 跟踪、前视、倒车许可 | `rpp_controller.yaml` |
| Rotation Shim 起步对齐和末端转向 | `rotation_shim.yaml` |
| MPPI速度、预测、采样、评分 | `mppi_controller.yaml` |
| 原生 Smac Lattice 全局规划、单次搜索预算 | `smac_lattice.yaml` |
| 无朝向到点导航的多朝向适配、候选数和总预算 | `xy_lattice_adapter.yaml` |
| 恢复顺序和重新规划频率 | `behavior_trees/navigate_with_recovery.xml` |
| 普通/occupied候选幅度、恢复速度与动作时限、unchecked幅度 | `recovery_actions.yaml` |
| 对方车身占据和路线软代价 | `peer_costmap.yaml` |
| 目标搜寻与观察预算 | `../../edgeai_mission/config/target_search.yaml`，中期场地用同目录的 `_midterm` 版本 |
| 单机救援接近、修正与停留 | `../../edgeai_mission/config/single_rescue.yaml`，中期场地用同目录的 `_midterm` 版本 |
| 车队定位接管与质量门槛 | `../../edgeai_mapping/config/fleet_localization.yaml` |
| 协作救援停车、修正与停留 | `../../edgeai_mission/config/cooperative_rescue.yaml` |
| 救援派发重试、冷却与等待 | `../../edgeai_mission/config/rescue_dispatch.yaml` |
| 独立SLAM、跨车扫描与公共图更新 | `edgeai_mapping/config/distributed_mapping.yaml`；起点和参与车名单在场地机器人配置中 |
| 多机器人前沿分配、超时、重试与让路 | `edgeai_mission/config/exploration.yaml` |
| 定位时过滤同伴回波 | `fleet_scan_filter.yaml`；建图过滤见 `edgeai_mapping/config/distributed_mapping.yaml` |
| 静态地图定位的 AMCL 异常修正过滤 | `amcl_correction_guard.yaml` |

加载顺序：公共配置 → 独立控制器 → 全局规划器 → 普通/朝向/救援到点策略。
`navigation_config.py` 组合配置；Lattice再统一矩形车身和5cm栅格。
控制器使用顶层 `FollowPath`；已删除历史 baseline/safe/conservative 和圆形对照配置。
控制器选择遵守 `--controller`。
公共速度平滑器仍会限制控制器输出，调速度时需同时检查。
RPP启动时从公共速度/加速度边界自动派生三个实例的预测前限制，并收紧旋转恢复边界。
改速度后重启，查看会话 `motion-limits.json` 和 `MOTION_LIMITS_WARNING`；流程见 `docs/navigation-speed-limits.md`。

修改后重启生效，检查对应会话的 `nav2-runtime.yaml`。公共配置是组合输入，不能单独作为完整Nav2参数文件启动。
已移除重复整套配置和旧生成脚本；依赖安装不再覆盖手调导航参数。

深度障碍默认读取 `depth_obstacles.yaml` 的 `enabled`。PowerShell `-DepthObstacles false`、Linux `--depth-obstacles false`
可关闭深度层；`true` 为每台启用导航的机器人开启各自的深度层。
关闭时既不加载深度层，也不启动点云降采样进程；相机仍可用于目标识别。
协作方式、限制和验证见 `docs/depth-obstacles.md`。

`goal_policy.py` 将 `recovery_actions.yaml` 写入各策略的运行时 `goal-policy-trees/*.xml`，包括自行退让分支；调参后重启并检查生成树。
普通恢复检查完整扫掠车身；occupied允许途中接触新增障碍格或增大重叠，但终点须减少实际车身占据；若起点仅padding接触，终点实际车身须保持无占据，padding接触须改善或保持在原占据格内且不增加面积。未知格和越界仍拒绝。
unchecked是候选耗尽后的最终回退，跳过地图碰撞检查，仍受里程计进展、TF等待、动作时限和最终速度链约束。
普通平移使用 `ordinary_linear_speed` / `ordinary_translation_time_allowance`；
occupied与unchecked分别使用各自的 `*_linear_speed`，共用 `translation_time_allowance`；
所有恢复旋转使用 `rotation_time_allowance`。候选和unchecked幅度不得超过 `max_distance` / `max_angle`，
执行插件的逃脱上限仍在 `nav2_common.yaml` 中独立约束。

恢复动作后的成功条件见 `behavior_trees/navigate_with_recovery.xml` 的 `RecoveryStartCheck`：
用当前策略的全局规划器从实际位姿试算到当前目标。仍报起点占据（205）则继续恢复候选；
其他规划失败交回导航处理，不要求探测路径到达目标。退让、普通恢复和 unchecked 均执行此检查。

恢复候选、普通恢复动作和占据逃脱读取原生 `recovery_costmap/costmap_raw`。
独立的 Nav2 Costmap2DROS 与导航一起管理生命周期，配置入口为 `nav2_common.yaml` 的 `recovery_costmap`；
窗口、车身、padding 和雷达参数继承局部代价图，深度由 `depth_obstacles.yaml` 同时开关，
复用现有降采样输出；不包含静态层、膨胀层或显式同伴标记。
`nav2_common.yaml` 各代价图的 `plugins` 中用 `peer_footprint` 声明同伴车身层，启动时按车队展开。删除某个视图的该项即可排除该视图；`peer_costmap.yaml` 的 `enabled: false` 为总开关。沿用公共 padding 和位姿过期时间；路径软代价仅加入全局。局部同伴层在膨胀层之前，恢复视图保留实际车身占据、不额外膨胀。unchecked 仍跳过恢复代价图检查。
Jazzy 原生代价图未注册组件且不产生 bond，因此使用原生可执行程序和独立的
`lifecycle_manager_recovery`（仅此管理器关闭 bond）；机器人启停同时控制两个导航管理器。
正常控制器仍使用完整局部代价图，
全局规划仍使用完整全局代价图。候选耗尽立即转入 unchecked，不重复空查至次数上限。
自适应恢复参数统一在 `recovery_actions.yaml`。每个动作后重新筛选并调用全局规划器核验起点。
用同一张当前恢复代价图比较动作前后车身接触面积和软代价，实际运动达到
`adaptive_progress_m` / `adaptive_progress_rad` 且未明显恶化时，
`continuation_bonus` 优先延续方向、`reverse_penalty` 降低立即反向的优先级。
`max_same_direction` 限制连续同向次数；无运动或接触变差时取消该偏好。
`retry_progress_m` / `retry_progress_rad` 决定新位置或新朝向何时可重新尝试历史动作。
unchecked 每次只选一个动作，下一轮先重新尝试普通筛选；跳过扫掠拒绝，不绕过下游底盘监控。
`unchecked_attempts` 限制最终回退次数，`max_total_attempts` 限制普通恢复总次数，
后者不会被实测进展重置。动作完成不等于脱困成功，仍以全局规划器的起点检查为准。

逃脱的 `recovery_no_progress_timeout_s` 和动作 `time_allowance` 均按 ROS 时间计时；
`recovery_progress_distance_m` 控制实测位移达到多少后刷新进展计时。
TF 等待仍由墙钟参数 `recovery_tf_wait_timeout_s` / `recovery_unchecked_tf_wait_timeout_s` 限制。

多朝向适配器只比较原生 Smac 返回的路径，不再次检查终点或逐点车身碰撞；
路径合法性由原生规划器判定，地图采样只用于软代价评分，不二次拒绝已规划路径。

底盘碰撞监控位于 `nav2_common.yaml` 的 `collision_monitor.DirectionalApproach`：
输入包含雷达 `scan` 和已有的深度采样点云 `camera/obstacle_points`，不新增深度图投影节点。深度输入高度范围和独立开关位于 `collision_monitor.depth`；`depth_obstacles.yaml.enabled` 或启动参数关闭深度障碍时，也关闭监控的深度源，避免等待不存在的数据。深度源同样遵循监控的 `source_timeout`，相机断流可能触发停车。
采用原生 `velocity_polygon` + `approach`，按输入速度选择前行、倒车、近零平移旋转区域。
区域从 `local_costmap.footprint` 自动生成，不含padding或预警距离：前行检查轴心前半车身，倒车检查后半车身，旋转检查当前完整车身。修改车身尺寸时自动联动，无需另改监控points。
减速提前量独立由 `time_before_collision`（0.4s）控制，按当前线/角速度预测车身运动；例如0.3m/s直行对应车身外约0.12m预测距离。`simulation_time_step`（0.05s）控制预测精细度，不再使用固定零线速度上限。
选中车身区域当前已有至少 `min_points` 个障碍点时仍会停车；反方向退出可通过切换至另一半车身放行。分半检查无法覆盖所有转弯扫掠，不能替代规划/恢复检查；传感器源超时仍可停车，unchecked 也经过该最终速度链。
修改 YAML/XML 后重启导航即可；修改 C++ 恢复插件或候选算法需要重编 `edgeai_navigation`。
