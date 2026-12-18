# 任务流程入口

代码归属见[模块边界](module-boundaries.md)。救援与搜寻编排安装为`edgeai_tasks`，候选计算安装为`edgeai_search`；布局变更后需重新构建。

默认流程为建图、搜寻、保存地图、定位接管，再对已定位目标执行单目标救援和协作目标救援。搜寻预算用尽后交接已定位目标，并记录未定位的 ID。任务树按固定规则调度，Shell 负责进程启动和清理。

疑似观察预算在 `src/edgeai_mission/config/target_search.yaml` 的 `search_suspects.max_positions_per_suspect`：每个候选独立计数，双车共享额度，只有实际派发的新观察点计数，失败重试沿用原点；总搜寻仍受 `search_max_positions` 和 `search_timeout_s` 限制。`src/edgeai_perception/config/suspect_targets.yaml` 的 `peer_filter_enabled` 开启对方车身过滤，采用图像时刻的估计 TF、导航运行配置的矩形车身和 padding，排除计数记录为 `peer_body_excluded`；缺少对方 TF 时保留检测并记录 `peer_tf_missing`。

使用 `-JointMapping` / `--joint-mapping` 时，两机同时探索同一张公共 SLAM 地图。初始激光配准和双方入图通过后开始建图，面积达标后结束探索并进入搜寻。公共 SLAM 故障或状态断流会终止本轮。救援前，顶层读取最终位姿、启用 AMCL 并复用已有导航进程。两个救援任务共用这次定位接管。详见[联合建图](fleet-task-coordination.md)。

联合探索现由独立任务层节点 `fleet_exploration_coordinator` 分配前沿；两个探索器只计算候选。任务树管理单车终态、超时、有限重试及空闲车让路，顶层仅调用任务和检查阶段门槛。详细边界、诊断局限及尚未接入让路的其他任务见[任务层协调](fleet-task-coordination.md)。

| 层级 | 定义位置 | 职责 |
|---|---|---|
| 总任务 | `src/edgeai_mission/config/integrated.xml` | 执行建图和搜寻，按已定位目标的类型派发救援 |
| 第一任务 | integrated.xml中的MappingAndTargetSearch、tasks/find_targets.xml | 无前沿后检查已知面积、不足则换位重启探索、按活动车辆分配观察点补搜缺失目标、保存输出 |
| 单目标救援 | `src/edgeai_mission/config/tasks/fleet_rescue.xml` | 给空闲机器人分配目标与停车点，处理失败重分配和末端修正 |
| 定位接管 | `integrated.xml` 的 `EnableLocalization`、`scripts/mission_localization.py` | 顶层持有定位进程、有限启动重试、收敛后放行、退出即取消后续任务 |
| 协作目标救援 | `src/edgeai_mission/config/tasks/fleet_rescue.xml` | 派发两处兼容停车位、按状态换点、检查共同停留 |
| 任务接口 | `src/edgeai_interfaces/action/ExecuteTask.action`、`src/task_executor.cpp` | 可反馈、可取消的单机和协作救援任务执行 |
| 单位适配 | `src/edgeai_mission/scripts/task_units.py` | 计算、派发、轮询、一次判定；复用navigation算法 |
| 每次导航 | `src/edgeai_navigation/config/behavior_trees/navigate_with_recovery.xml` | 规划、控制与恢复；两机及各到位策略保留共同恢复入口 |
| 启动 | `scripts/simulation/run-autonomous-mission.sh` | 参数、进程、日志和清理，不决定业务顺序 |

协调器通过 `/mission/tasks/single_rescue/execute`、`/mission/tasks/cooperative_rescue/execute` 调用任务，接收Feedback和Result。任务树通过内部服务调用单位算法，再调用各机器人的Nav2 Action执行运动。候选计算和试规划都不移动机器人。

`ExecuteTask` 的 `task_id` 标识调度请求，`target_ids` 指定要救援的标记 ID。单目标救援可传一个 ID，也可一次传入多个单目标，由现有派发器分配给空闲机器人。协作救援每次接收一个协作目标 ID。结果包含请求 ID、请求目标、已完成目标，以及 Action 的成功、失败或取消状态。未完成目标的原因可从结果 JSON 查看。两个救援 Action 共用执行锁，上一任务完成清理后才能接收下一任务。

双机配置下，Task 2A 通过 `/mission/tasks/fleet_rescue/execute` 运行联合救援树。定位接管后，调度器优先派发单目标；当可用的单目标均已派发时，空闲机器人可先去同一协作目标的一处停车位。协作停车位经几何筛选后交给 Nav2 规划。新发现的单目标允许在共同停留开始前改派一台车，改派等待旧导航终态；共同停留开始后先完成协作。Task 2B 按指令依赖关系派发指定目标，同样走联合救援树，且不会接纳列表之外的新目标。

## Task 2B 可编辑测试

Windows 在仓库根目录运行：

```powershell
.\Start-Autonomous-Mission.ps1 -Arena competition -Task2BPlan src/edgeai_mission/config/task2b/competition_dependencies.yaml
```

Linux 或 WSL 使用 `bash edgeai.sh mission --arena competition --task2b-plan src/edgeai_mission/config/task2b/competition_dependencies.yaml`。加 `-CheckOnly` 或使用 `bash edgeai.sh check` 可以先验证计划和运行环境。

可以直接编辑 YAML 或传入自己的文件。`target_id` 对应场地标记 ID，每轮每个目标最多出现一次。`requires_success` 填前置目标的数字 ID 列表，无依赖时填 `[]`。同批就绪的单目标由现有派发器并行分配，协作任务独占两个机器人。依赖失败后，该任务记为 `blocked`，已经成功的目标仍保留结果。`competition_parallel_then_t2.yaml` 验证并行单目标及单条依赖，`competition_cooperative_first.yaml` 验证协作先于单目标。推理和核验见 [R1 说明](r1-task2b.md)。

这个测试在 2A 结束后从当时的位置继续，复用最终地图和定位。Windows 集成脚本未传计划文件时默认在 Task 2B 弹出指令窗口；每轮执行结束后可以继续输入，输入 `:quit` 结束 Task 2B。加 `-DisableTask2B` 只运行原有任务。交互计划和结果按轮次保存在 `task2b-round-N/`，固定计划仍保存在会话目录的 `task2b-plan.yaml`；`mission-result.json` 的 `task2b_results` 记录各任务状态。

任务树负责救援判定，协调器负责调度和汇总。导航成功只表示到达导航要求，必须另行通过救援距离、有效数据、停车与连续停留检查。

Task 2B 的失败目标在动作已安全收尾时可单独补试一次；优先执行尚未尝试且已就绪的任务。已成功的目标不会重派，仍失败的目标只阻塞依赖其成功的后继任务。

单机和协作救援通过任务判定后，`rescue_success_log.py`读取当前会话的Gazebo真值历史，输出每台机器人的真值距离、朝向误差、距离/朝向估计误差和目标定位误差，并核验停留时段的采样距离、朝向与位姿差分速度。协作救援要求两车覆盖共同停留时段。终端和`events.log`用OK/ERROR/WARN分别显示真值核验通过、未通过、无法确认；结构化明细写入对应救援结果的`success_evidence.truth_verification`及`robots[].truth`。真值记录不再依赖导航TF成功，启动时保存`truth-targets.json`以保留目标真值。核验只用于仿真评估，不向导航提供真值，也不改变任务树的估计位姿判定。

前沿探索的`/robotN/navigation/assigned_frontier_to_pose`使用frontier策略：输入朝向作为候选排序/等代价时的偏好，`GridBased`比较多朝向路径；局部采用`FollowPath`和位置检查器`general_goal_checker`，到位只检查位置，不执行最终转向。普通位置点、补充换位等共用这一多朝向规划策略；显式朝向点及最终救援仍使用`GridBasedHeading`原生固定朝向规划。当前前沿朝向由探索器的出发位置到目标的方向生成，不等同于精确的未知区域表面法线。

多朝向入口为`smac_lattice.yaml`的`goal_heading_mode`、`goal_heading_count`、`heading_search_budget_s`、`heading_reuse`。实现参考[最新上游Smac Lattice](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/planners_plugins/smac/smac_lattice/configuring_smac_lattice/)的DEFAULT/BIDIRECTIONAL/ALL_DIRECTION模式。当前安装的Jazzy 1.3.13没有原生多目标朝向搜索，因此在`XYLatticePlanner`中作兼容：ALL_DIRECTION按`goal_heading_count`在全周分散选取原语朝向（默认4，0表示全部，当前最多16），不自动扩增候选数，各候选仍由原生Smac Lattice生成、碰撞检查；在共享2秒墙钟预算内比较返回路径，综合路程、地图代价、旋转和倒车评分。此评分参考上游analytic-expansion的路径积分，不是原生A*内部g值，也不保证全局最优；日志记录实际尝试数、可行数、分数和耗时。取消检查按原生搜索迭代周期执行，预算是协作式时间限制。

默认复用同一目标已成功的朝向，失效时再比较其他方向；关闭`heading_reuse`可每次重算全部候选。已移除原来NavFn建议朝向及“一次只试一个方向”的逻辑。朝向不合法会在同一次规划内尝试其余方向；起点占据、越界、TF错误及外部取消仍直接交给既有处理，不隐藏错误。2026-11-10真实Nav2无运动测试：窄槽固定朝向失败，16候选找到1条可行路径；开阔区域16候选中12条可行，选择沿路径方向的低分路线；重复规划只尝试1次缓存朝向。尚未进行新的Gazebo导航测试。

导航入口职责：`goal_policy.py`定义每种请求的规划器/控制器/到位检查器及路由；`navigation_requests.py`接入Action与RViz选点和手动朝向开关；`navigation_telemetry.py`只观测里程计、路径跟踪和恢复证据，不派发或取消动作。`navigation_authority.py`保留执行槽互斥、确认原Action终态、取消和模式交接、状态不明时禁止重复派发。任务检查、换位/探索切换、救援重试规则仍在协调器和任务行为树中；这些组件运行在同一个导航接入进程，不新增ROS节点。

单机救援配置为 `src/edgeai_mission/config/single_rescue_midterm.yaml`，协作救援为 `cooperative_rescue.yaml`。导航失败次数与救援重做次数分别控制；运行时写入 `mission-runtime.json` 的 `task_navigation_attempts`、`task_attempts`，表示包含首次的尝试次数。重试不重置总预算；Nav2内部恢复次数独立。

运行树快照在会话的 `mission-trees/`。`mission.log` / `mission-events.jsonl`记录调度与反馈；`task-unit-events.jsonl`记录单位操作结果；最终查看 `mission-result.json`、`rescue-result.json`、`cooperative-result.json`。

停止总任务：

```bash
ros2 service call /mission/stop std_srvs/srv/Trigger '{}'
```

响应只表示收到请求，最终结果在清理确认后发布。参数/树修改后重新启动会话。

实现边界、验证与剩余拆分工作见 [重构记录](history/mission-refactor-status-2026-11-10.md)。完整比赛模式、单位行为与异常清单见 [设计文档](history/mission-behavior-tree-design-2026-11-10.md)，其中规划项不等于已实现功能。

目标随SLAM局部修正及静态地图交接机制见 [目标地图绑定](target-map-anchoring.md)。交接前先固定最终地图与关键帧目标，再保存地图并启动AMCL。

任务分别检查前沿建图和目标搜寻。目标清单与任务类型来自场地配置，`find_targets` 补搜尚未定位的目标，并将结果写入 `target-search-result.json`。搜寻结束后，车队定位接管，再由救援调度器按目标类型和机器人可用性派发任务。

建图期间，`MappingAndTargetSearch`发现本轮所需目标均有地图位置和朝向后，关闭途中观测转圈的派发；已开始的观测正常结束，前沿探索继续。若交接时仍缺目标，`find_targets`照常补搜。

建图门槛在 `src/edgeai_mapping/config/mapping.yaml`：默认已知面积至少 **18 m²**。协调器订阅原始 `/map`，按所有有效已知格（空闲及障碍，0～100）数量乘分辨率平方统计；不统计未知格，不使用外接矩形面积。无前沿只是重新检查门槛的信号，不直接授权任务切换。面积达标后才进入缺失目标搜寻，达到面积也不会提前打断仍在进行的前沿探索。

面积不足时，树暂停探索导航派发，并行执行`AwaitFrontier`检测和有净空的分散观察位置换位导航。`paused_map_processing_enabled: true`使探索器继续以2Hz接收地图、处理代价地图和计算前沿，但不抢占导航槽；可用候选数通过`/explore/available_frontiers`发布（-1表示数据不齐）。发现前沿后由协调器树终止换位分支，等待取消清理，再由探索任务派发前沿导航。任务切换规则在树中，权限节点仅执行控制槽交接。

2026-11-10验证：协调器27项、换位适配4项及真实探索器暂停/检测/恢复测试通过，未运行新Gazebo仿真。探索器上游抢占套件仍有3项旧断言失败（涉及低收益取消及settle），在移除此轮监测改动的独立基线中同样复现；不能将完整上游回归记为全通过。

最多补充3轮，换位超时由`mapping.yaml`的`reposition_timeout_s`控制（当前60秒），不重置探索总预算；换位沿用普通位置到达策略和Nav2恢复。换位超时会先取消并确认结束，再恢复前沿计算；外部取消、控制权被夺取、缺少可用观察位置、前沿监测失联、恢复任务控制失败或次数耗尽均报告失败，不进入救援。`MAPPING_AREA_READY/INSUFFICIENT`记录面积和轮次；`MAPPING_FRONTIER_AVAILABLE`记录树切换触发。换位动作记录在`mission-stage.log`、`rescue-events.jsonl`，位置保存在`mapping-supplement-positions.json`。无前沿时仅记录一次`FRONTIER_EMPTY_DIAGNOSTICS`，分层对比原图、决策图和代价筛选后的簇大小，并在`frontier-diagnostics/`保存当时的地图/代价地图/位姿，供离线重放。面积门槛`min_known_area_m2`随场地设定，写在各场地配置（仿真`config/arenas/robots_*.yaml`当前20 m²，真机`real_test.yaml`当前5 m²），不等于完整覆盖证明。

2026-11-11停留判定修复：协作救援的短暂TF/时钟回调错序只等待数据，不立即否定已有停留证据；等待期间不推进计时。距最后有效采样超过`max_data_age_s`、时钟回退或实际距离/朝向/停车/定位条件不合格仍清零。`WAITING_DATA`新增原因、样本年龄和`dwell_retained`，避免静默重置。单机救援真值核验使用任务结束采样时间前的10秒窗口，边界用相邻真值插值；最多等待3墙钟秒补齐末端审计记录，不把停留前转向纳入核验，不改变导航或任务判据。

建图成员、定位成员及任务成员分别写入 `mission-runtime.json` 的 `fleet`。单车建图时也可由两车协作救援，非建图车从初始相对位姿和自身里程计获得先验，再通过 AMCL 收敛。双车建图直接采用双方最终 SLAM 位姿。顶层负责地图保存、初始位姿和定位生命周期。定位启动次数、预算与收敛阈值集中在 `src/edgeai_mapping/config/fleet_localization.yaml`。当前适配器支持 robot1 和 robot2。

定位生命周期按命名空间管理：根 `/shared_localization_manager` 管理公共
`map_server` 与机器人1的 `amcl`，`/robot2/localization_manager` 管理本命名空间的
`amcl`。顶层定位运行节点依次启动两组，重置时先机器人2再公共地图组；单车配置只启动根组。
Nav2的bond使用相对话题和节点短名，不能把 `robot2/amcl` 直接塞入根组的节点列表。
此前会话 `20261111-232015-311` 的协作救援接管与 `234335-804` 的提前定位交接均因此失败：
机器人2 AMCL已激活，但根管理器等待其bond超时。真实map_server/双AMCL隔离测试已验证
启动、重置、重启以及超过默认心跳超时窗口的持续连接；未运行新的Gazebo任务。

2026-11-12 协作救援停留连续性修复：新视觉观测更新目标坐标后，按最新坐标重新检查两车的
距离、朝向、停车和定位条件；全部合格则继续累计停留，不因2cm级坐标更新清零。
实际条件不合格或有效采样中断仍按原规则重置。任务行为树与旧专项执行入口采用一致规则；
本次未放宽救援范围、朝向或停留时间。

定位接管成功后，`mission_localization` 释放初始化用的地图、雷达、里程计、权限订阅及动作客户端，仅保留定位进程监管和对方位姿发布。AMCL继续正常激光跟踪；`nomotion_update_interval_s` 只控制首次收敛时的停车强制更新。独立P2/协作测试仍先完成自身定位初始化，再执行救援任务。

## 时间基准

导航、退让、搜寻、末端修正、恢复无进展、救援停留与任务总预算使用 ROS 时间。仿真暂停不会消耗这些预算；真机使用系统时间。通信发现、请求接受/取消、数据接收新鲜度、进程启停及算法计算预算仍使用墙钟/单调时钟。

生成运行配置前设置 `EDGEAI_USE_SIM_TIME=true`（仿真，默认）或 `false`（真机）；该值写入 `mission-runtime.json` 的 `use_sim_time`，供本地与 R1 节点共用。不要在有活动任务时切换时钟。任务配置使用 `execution_timeout_s`，生成配置中各任务预算为 `task_timeout_s`；旧的 `wall_timeout_s` / `task_wall_timeout_s` 已移除。`single_rescue.yaml` 中 `unit_response_timeout_s` 限制救援轮询单元的 ROS 响应时间；阶段操作的时间基准见 `stage_management.yaml`。
