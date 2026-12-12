# 任务层多机器人协调

## 机器人运行时与手动生命周期控制

集成启动脚本只拉起仿真、通信、监控和轻量 `stage_manager`。R1 的阶段行为树通过
`/mission/stages/manage` 请求建图、保存地图和定位；桥接后的本机运行时负责进程启动、
就绪检查和退出清理。运动专项测试仍可独立启动导航。

集成任务顺序为 **建图 → 保存并冻结地图 → 开启定位 → 搜寻 → 救援**。搜寻不再更新地图或运行前沿探索器；救援复用搜寻期间的定位。搜寻结束只导出新目标快照，不重新保存或优化地图。

搜寻失败但清理已确认所有本任务车辆停车时，集成树允许部分结果进入后续救援，保留失败原因与未找到目标名单。导航取消终态丢失可由新鲜的 STOPPED/IDLE 确认消解；控制权已变更或停车未确认仍不可直接交接。
没有可用目标时跳过固定救援，继续后续 Task2B，不因目标列表为空而重新启动整轮搜寻。

定位交接预算统一在 `src/edgeai_mapping/config/fleet_localization.yaml`：总预算
`startup_timeout_s` 为 600 ROS 秒，`localization_startup_timeout_s` 为 90 墙钟秒，
`handover_capture_timeout_s` 为 45 墙钟秒。各车控制权请求并行发送，逐车确认；
调用方等待超时后可重新附着仍在启动的进程，不立即重建。原生生命周期管理器明确
返回失败而节点仍 ACTIVE 或处于混合稳定状态时，先 RESET 再启动；在途命令不重复发送。
日志 `HANDOVER_PHASE` 区分先验捕获、定位启动、导航就绪、控制权和收敛阶段。
定位同伴过滤器首帧使用保存的交接位姿及本车 base→laser 静态变换；定位器产生
正式 map→odom 后改用扫描时刻 TF，后续 TF 延迟仍按队列等待/丢帧处理，不回用初始先验。

地图对应的 `robots*.yaml` 用显式名称名单选择参与者，例如：

```yaml
robot_count: 4                  # 注册/仿真车辆总数，不决定任务参与者
mapping_robots: [robot1, robot3] # 首项为建图参考车
search_robots: [robot2, robot4]
rescue_robots: [robot1, robot2, robot3]
```

名单必须非空、无重复，且属于注册车队；未知车辆直接报错，不静默截断。`mapping_robot_count` 和启动入口的 `JointMapping` 开关已移除，单车建图直接写单元素名单。前沿、搜寻和救援派发各用对应名单。默认单救援和协作救援共享救援名单，单项协作仍分配两车；Task2B可显式启用注册的待机车。

切换定位时先保留全部注册车辆的初始化结果，再按搜寻名单启用持续定位、导航和感知；其他车休眠。进入救援时调用 `activate_rescue`：先确认旧导航终止，再暂停不参与的车辆，恢复名单内车辆；不重新加载地图或重复定位初始化。`activate_search` 可恢复搜寻名单，二者也可通过手动生命周期接口调用。

在 PowerShell 中手动操作当前 R1 会话：

```powershell
.\R1-Coordinator.ps1 Runtime -RuntimeOperation status
.\R1-Coordinator.ps1 Runtime -RuntimeOperation enable -Robots robot4
.\R1-Coordinator.ps1 Runtime -RuntimeOperation disable -Robots robot4
.\R1-Coordinator.ps1 Runtime -RuntimeOperation restart_navigation -Robots robot3
.\R1-Coordinator.ps1 Runtime -RuntimeOperation start_mapping
.\R1-Coordinator.ps1 Runtime -RuntimeOperation start_localization
```

可用 `-Session <名称>` 指定会话。耗时请求异步执行，脚本打印请求 ID 并等待结果；
`runtime-command-<ID>.json` 保存结果。HTTP `runtime` 接受 `command`、可选 `robots`
和可选幂等 `job_id`；`runtime_status` 用同一 `job_id` 查询。请求不能传任意命令或路径。
控制请求与正在执行的生命周期操作互斥；手动操作不会自动改写任务树的阶段进度。
建图阶段参与者固定；动态启用车辆要求公共地图定位已完成。

救援分配器订阅当前会话的运行管理状态，按注册车队建立接口，按实时启用集合派发。
启用车辆在导航就绪并确认取得控制权后加入当前任务；停用先公布 `DISABLING`，
停止接收新目标，等待原导航确认终止后才休眠导航和定位。被撤车辆的目标释放给其他车，
撤车不计入目标不可达重试次数。全部休眠时不派发，仍受本轮任务总预算约束。
再次 `enable` 会检查实际生命周期：健康节点保持运行、暂停节点恢复、清理后的节点重新配置。
`restart_navigation` 先公布不可派发状态并停止旧导航，再重新配置导航与恢复代价图，确认旧任务终止后重新加入分配。该操作保留定位、感知及地图；失败保留 `ERROR` 并返回原因，不报告虚假就绪。
独立 Nav2 服务进程异常退出由 `navigation_launch.respawn` 重拉；上述命令负责生命周期恢复。组件容器整体崩溃、launch 父进程或权限节点退出尚不能通过该命令重建；接口会超时失败，需要恢复对应进程，不能把生命周期重置当作任意进程重启。

每项协作目标独立维护两个停车槽及共同停留检查，可并行准备不同协作目标。
两车正在前往某项协作时，其他空闲车可先去另一协作目标的一个停车点。
各项任务共用车辆预约和停车点相容检查，一台车不会同时被分给两个目标。
固定任务的目标类型来自地图 `targets_*.yaml` 的 `targets[].type`，
也可用启动入口的目标 `ID:single/cooperative` 配置覆盖；Task 2B 使用每项指令的
`rescue_type`，省略时沿用配置。同一目标可在新指令中切换单车或两车救援要求。
LLM 每轮请求附带有限长度的车队快照，区分注册、启用、忙碌、数据缺失及未知健康状态。
实时快照记录为 `rescue-fleet-status.json`，不会将历史启用记录当作当前健康证明。
Task 2B 可返回 `enable_robots`、`disable_robots`；纯启停指令使用空 `tasks`，
保留当前任务计划。显式指定尚未启用的车辆会先启用；同一指令不能停用又分配同一车辆。

本机调试使用 `bash scripts/ros/ros-command.sh python3 scripts/ros/manage_stage.py status`
及同名操作；机器人启停使用 `scripts/remote/robot_control.py --session <名称>
--robots robot4`，加 `--disable` 休眠，加 `--restart-navigation` 重置导航。
本地 ROS 接口分别是 `/robot4/runtime/set_enabled`（SetBool）和
`/robot4/runtime/restart_navigation`（Trigger）。客户端须使用对应会话的 ROS 域。

`edgeai_tasks/mixed_rescue.py` 在同一个派发循环中处理普通和协作目标，两类工作共用本轮配置车队的导航槽。每个协作目标从合格车辆中选两台。导航中和已到位车辆占用名额，两名额已有归属时停止选组。停车导航确认失败后释放失败车辆的名额，保留已到位搭档，允许其他合格空闲车辆接替；分配优先选择连续导航失败较少的车辆，再比较接近距离。原车按现有冷却时间和重试预算重新参与分配，起点或 TF 故障不会直接否定目的停车点。两车到位后执行救援检查、末端修正和共同停留，检查明确失败的车辆才释放其停车点，未归因的检查异常保留组合并按现有重试预算和目标期限重试。到位成功清零连续导航失败次数。仅剩一台已停车且没有可兼容的搭档停车点时，允许释放单车预约并记录 `COOPERATIVE_PARKING_RELEASED` 及原因。Task 2A 新发现的普通目标可以在共同停留开始前抢占一个协作槽。带指令的 Task 2B 按接近距离比较就绪的普通与协作工作，依赖随本轮目标成功结果滚动解锁。

顶层 `mission_coordinator` 选择任务并检查阶段门槛。每个任务的 Action 服务运行任务行为树；任务层协调节点跟踪参与车辆的状态，编排分配、并行执行和失败处理。独立探索器只提供候选，Nav2 执行路径规划、控制和单车恢复。

探索任务当前实现位于 `src/edgeai_mission/edgeai_tasks/exploration.py`，节点名为 `fleet_exploration_coordinator`，任务树为 `src/edgeai_mission/config/tasks/explore.xml`。参数在 `src/edgeai_mission/config/exploration.yaml`。探索按会话的 `fleet.mapping_robots` 运行，共用同一套任务树和分配逻辑。

探索候选按公共 `map` 坐标合并为共享池，过滤过期/无效来源并按端点坐标去重，
不归属于提供它的机器人。任意持有控制权、位姿有效且导航槽空闲的车都可领取，
再由接收车自己的Nav2规划、碰撞检查和恢复；来源车的代价检查不等于接收车可达证明。
目标间距仍由 `reservation_radius_m` 保证，失败历史与冷却仍按机器人分别保留。
部分来源断流时仍可使用其余来源的新鲜非空候选。所有配置的探索来源均发布新鲜空列表后，才进入探索完成确认。
状态中的 `candidate_count` 是共享池数量，`frontier_source_counts` 是每个探索器原始数量，
`null` 表示来源不可用。

## 共用分配规则与单目标救援

搜寻任务的 `config/search.yaml` 单独设置并行目标间距 `reservation_radius_m: 0.40`，
失败历史匹配半径 `history_match_radius_m: 0.10`。
疑似目标已完成观察位的去重间距在 `target_search_midterm.yaml` 的
`search_suspects.min_view_spacing_m: 0.10`；已观察位置不再套用并行目标间距。
候选枚举和过滤不消耗实际观察次数，只有派发的候选才计数。`search_max_positions` 限制每车访问次数，`search_suspects.max_positions_per_suspect` 限制车队对每个疑似候选的合计访问次数。
并行目标间距不替代 Nav2 的实际车身碰撞检查，探索和救援分配的间距不受此项修改影响。

探索、搜寻和普通目标救援共用 `edgeai_tasks/fleet_assignment.py` 的资格判断、预留和失败重试规则。
探索和搜寻按候选位置记录失败，普通目标救援按机器人与目标 ID 记录失败。
分配逻辑由任务执行器调用。任务执行器持有导航动作、取消终态和预留，并通过 ROS 发布状态与事件。

普通目标救援从本轮目标清单和定位结果生成停车候选，检查完整车身、padding、其他车辆的当前位置和已预留停车位。
分配时先最大化同时出发的车辆数，再用接近距离估计最长行程，最后比较总距离。
实际路径由各自的 Nav2 规划。单个目标最多分给一台车，单车或单目标走同一流程。

`config/tasks/fleet_rescue.xml` 先取得控制权，再核对目标，然后循环派发与检查。每台车独立导航、修正和计时。
失败或超时后等待动作终态，再放开该车和目标供重新分配。目标坐标更新导致的取消不计入失败预算。
无法分配或所有参与车辆重试额度耗尽的目标记为跳过。逐目标完成情况以 `completed_target_ids` 为准，阶段终态单独记录。
救援派发、重试和墙钟超时在 `src/edgeai_mission/config/rescue_dispatch.yaml`。到位、修正与停留要求分别在同目录的 `single_rescue.yaml` 和 `cooperative_rescue.yaml`。

选地图时，启动器读取 `config/arenas/targets*.yaml`。其中 `targets` 定义 ID 和类型，数量从本轮选用的清单计算。
`rescue_rules.single` 和 `rescue_rules.cooperative` 覆盖导航包的救援默认值。
单机器人救援类型统一使用 `single`（目标清单、LLM `rescue_type` 和计划 `kind` 均相同）；旧自定义计划中的 `normal` 需要改名。
`normal_offset_m` 表示沿标记表面法线的停车距离，仍保留该几何名称。
普通目标有 `target_radius_m` 时按标记中心判定，否则按偏移后的停车点和 `position_tolerance_m` 判定。
`simple`、`competition`、`rooms`、`obstacle_rooms` 的地图救援规则按 2026-12-04 发布的
`docs/competition/KTH_EdgeAI_Final_Competition_Rulebook.docx` 调整：单救援距离≤0.50 m，
协作救援两台不同机器人各≤0.70 m，距离从机器人底盘中心到标记中心的地面投影计算。
`heading_required: false` 表示救援判定和真值核验均不要求朝向；停车候选仍保留朝向用于车身检查，
`alignment_enabled` 仍允许距离不足时修正，实际转动会重置静止计时。
按照开发测试设置，两类 `dwell_s` 均为 **2秒**；正式规则要求 **10秒**，正式运行前应在地图配置中改回。
12月8日的160 mm标记、正式ID/名称映射及部署资源已接入，见[最新比赛资料](competition/README.md)。
历史 `midterm` 配置保留原要求。导航停车点容差和圈边余量不作为正式验收距离的替代。

新版规则还有以下接入差异，当前没有据此自动改变任务流程：

- 比赛参赛车队共四车，建图允许一至两车，其余车停在起点。运行时按本轮配置的机器人名称和命名空间处理车队，建图和任务可使用各自配置的子集。
- 第一阶段不要求找齐目标或完整覆盖才结束，阶段末应冻结并导出地图、目标、全部机器人状态；后续更新不得覆盖该评估快照。
- 三阶段保留地图、目标、机器人状态，第三阶段从第二阶段末位置继续，不重新摆车。
- 第三阶段支持全局/相对坐标虚拟目标、指定机器人、任务修改和增援人数；当前计划可输入这些要求，完成标准取指令或配置。第二阶段协作默认两车，第三阶段可按指令增加参与人数。
- 各阶段要求在边缘节点集成信息、派发并记录结果；第三阶段推理必须在指定边缘节点运行，禁止外部云推理。
- 需要按阶段导出任务分配、救援结果、机器人状态以及原始指令、模型输出和任务更新；四车状态与阶段相对时间都应保留。
- 时限尚有正文/速览冲突：总览及正文为6/8/8分钟，分节速览为8/6/6分钟。等待组织方澄清，不据此覆盖现有测试预算。
- 正式运行禁止故意碰撞。当前 unchecked 脱困测试策略需要单独评估比赛安全性；本次未修改恢复策略。
协作目标的 `radius_m` 以标记为中心。两类目标分别配置 `dwell_s`，仿真地面标圈和真值核验使用相同的距离基准。
目标的 Gazebo 世界坐标用于生成场景和真值，任务仍使用实时定位得到的地图坐标。

`/single_rescue/fleet_status` 和 `/single_rescue/task_state` 提供任务状态和分配事件。
`single_rescue-assignment-result.json` 保存分配和失败历史，`rescue-target-<ID>.json` 保存逐目标结果及可用证据，
`rescue-result.json` 汇总完成和跳过的目标。仿真真值核验有独立结果。

```text
取得参与探索车辆的任务控制权
循环：
  汇总导航终态、超时及控制权状态
  根据新鲜候选更新共享池，过期目标取消后等待动作终态
  为其余空闲车辆分配前沿
  检查所有候选来源是否持续为空且动作是否均结束
确认动作终止，保存任务结果，释放控制权
```

`/exploration/fleet_status` 每秒按车辆 ID 发布控制权、导航阶段、位姿、活动目标、候选新鲜度和失败历史。`/exploration/task_state` 发布事件，`fleet-exploration.log` 保留事件，`exploration-result.json` 保存任务结果。

## 失败处理职责

探索任务树的 `refresh_frontier_goals` 接收独立探索器的候选更新。活动目标附近
`frontier_match_radius_m` 内任一来源仍有候选则继续；所有配置的探索来源均新鲜、连续多个共享快照不再包含该区域，
且经过 `frontier_update_hold_s` 和下发后的 `frontier_min_navigation_s` 墙钟时间，
才取消旧导航。候选短暂漂移、数据不可用或过期不会触发换点。旧动作结果确认后，
还需控制权状态为 IDLE，再按最新候选重新分配；有效空列表可以终止过期导航，
但不会凭单次空列表结束探索。正常换点不增加失败次数或触发让路。
此检查仅加入探索任务树，不取消搜寻、让路或救援动作。

| 情况 | 处理者及动作 | 结束条件 |
| --- | --- | --- |
| 单车局部停滞、占据、控制失败 | 单车 Nav2 树执行恢复 | 导航返回明确终态，或任务取消并确认终止 |
| 到点导航超时 | 任务协调器取消，等待终态，记录本次失败 | 不允许未知状态的执行槽接收新目标 |
| 导航失败且空闲车阻挡 | 导航恢复树调用共享退让能力，完成后重规划 | 让路成功/失败均有结果，受次数及任务总预算限制 |
| 前沿反复失败 | 保留按机器人分开的失败记录，换候选，有限冷却重试 | 重试耗尽报告失败，不伪装成探索完成 |
| 到达同一前沿仍无地图变化 | 等待地图刷新，限制重复到达次数 | 存在候选时不得报告完成 |
| 救援停车点不可达、目标更新 | 既有 单目标与协作目标救援 任务树重新选点或修正 | 按救援距离、朝向、停车和停留条件检查 |
| 控制权被人工接管、状态失联 | 停止任务并清理自己持有的动作 | 不覆盖操作员的新控制命令 |

## 阻挡诊断和让路

`edgeai_nav/yield_routes.py` 比较保守车身包络下的静态通路与加入同伴车身后的通路，以识别造成阻挡的车辆。静态图本身不通、搜索预算耗尽或数据缺失时，无法确认阻挡。此判断基于静态模型，实际导航仍使用实时障碍层和碰撞检查。

请求方须已停止移动。同伴须持有相应任务控制权、处于 MANUAL 和 IDLE，导航槽空闲，并具有新鲜状态和静止里程计。退让位置依据请求方、原通路及静态净空筛选，经对应同伴的 `/<namespace>/navigation/yield_to_pose` 派发，保留原生规划和障碍层。

导航恢复树使用请求方命名空间下的 `navigation/check_peer_blockage` 和 `navigation/yield_checked_peer`。请求中的位姿是受阻路线的终点。共享服务逐台检查符合条件的阻挡车辆，一台完成移动后重新判断通路，仍受阻时可尝试其他同伴。每个退让请求串行处理，退让专用导航树不递归触发退让。尝试预算配置在 `edgeai_navigation/config/peer_yield.yaml`，控制权序号变化时重置。

退让结果以同伴导航 action 的成功终态及零错误码为准。终态后的 TF、移动距离和静态通路仅作诊断，不覆盖导航成功；数据缺失记录为未知及具体原因。之后请求方执行实际规划与路径跟随；仍失败则继续请求已确认的附近阻挡车辆退让，不要求圆形近似诊断再次判定阻挡。只有退让请求失败，才尝试自身退让和普通恢复。退让候选、次数及任务总预算仍有效。unchecked 动作为仿真最终回退。取消须等待退让车动作终态，终态无法确认时服务返回致命错误。

## 原生命名空间

机器人数据、导航 Action 和控制权服务位于各车配置的命名空间。公共地图 `/map`、TF 话题、目标登记 `/targets` 和任务调度接口由车队共享。

Nav2生命周期管理器与各自机器人处于相同命名空间。定位时公共地图管理器只管理 `map_server`；每车的 `localization_manager` 只管理本地定位节点（集成任务默认 `slam_localization`，静态地图专项测试使用 `amcl`），避免跨命名空间bond连接错误。

建图交接先冻结目标坐标，保存最终栅格地图及 `.posegraph`、`.data` 位姿图，再关闭建图节点。定位车队的各车用 SLAM Toolbox 定位模式读取同一份冻结图，仅更新各自的 `map → odom` TF，不继续回环或改动公共地图。公共 `/map` 由一个 `map_server` 发布；各定位实例的私有地图话题隔离，不参与导航地图更新。启动顺序为公共地图、每车定位、激光匹配收敛检查，全部就绪后才派发救援；重置时顺序相反。

后端在 `src/edgeai_mapping/config/fleet_localization.yaml` 的 `backend` 选择；SLAM 匹配参数在 `src/edgeai_mapping/config/slam_localization.yaml`。`fleet_slam_localizer` 复用上游定位算法，仅适配保存图内的多雷达注册、新接入车辆的雷达模型以及生命周期与位姿消息发布。

会话的 `mission-runtime.json` 分别记录建图、定位和任务参与车辆。

旧AUTO探索导航入口和观察暂停/恢复服务已移除。权限节点仅提供MANUAL（任务/手动接管）和STOPPED；探索器只生成候选。状态中的 `explorer_paused=true` 表示探索器不直接派发导航，不代表停止候选计算。运动测试保留。

RViz 将每辆车的路线和 `/<namespace>/truth/markers` 真值叠加层放在各自的显示组中。公共 `/map` 保持共享。实时日志按配置车辆 ID 定期汇总最近状态，缺少数据时显示 `no data`。

### 节点生命周期与阶段交接

- 导航、权限和共享退让服务由会话启动器持有，贯穿建图、搜寻和救援；任务树只派发或取消动作，不随每个目标重启这些节点。
- 共享退让服务按实际车队创建端点。轻量模式保持订阅稳定，空闲时暂停动态 TF/里程计处理，请求结束后释放动作状态；避免在执行器运行中反复销毁和重建订阅。异常退出后由启动器延迟 2 秒重启。
- 导航树的可选退让动作在执行时连接服务，连接或结果超时返回失败，由自身恢复接管。退让服务离线不应阻止整棵导航树加载。
- 建图完成后，定位所有者保存最终地图和目标绑定，停止建图 TF 发布，再启动定位；确认配置车队各导航生命周期节点已激活、定位收敛后交给救援。定位所有者跨救援任务保留，不按目标重复初始化。
- 退出时先结束动作和任务工作进程，再停止其拥有的定位及导航进程；ROS 生命周期状态和任务行为树状态分别管理。

### 阶段管理接口

本地 `stage_manager.py` 持有准备阶段工作进程和持续定位进程。任务树的 `MissionStage`、`EnableLocalization` 通过 ROS 调用它，不再直接创建这些进程或读取阶段结果文件。它只接受操作名称，使用本地会话配置，不接受远端传入的文件路径或任意命令。启动器负责启动该管理节点，结束任务协调器后再关闭它。

| 接口 | 用途 |
|---|---|
| `/mission/stages/manage`，`edgeai_interfaces/action/ManageStage` | 可取消的阶段操作，反馈进度，返回成功或具体失败原因 |
| `/mission/stages/status`，`std_srvs/srv/Trigger` | 随时查询当前操作与定位状态 |
| `/mission/stages/state`，`std_msgs/msg/String` | 1 Hz 状态和 transient-local 最新状态，供协调器监督 |

操作名称为 `quiesce`（停止并确认探索车辆停稳）、`save_map`、`supplement_mapping`、`resume_exploration`、`start_localization`、`stop_localization`。定位启动成功后持续运行；再次启动会复用已就绪进程。准备操作结束会释放其工作进程。并发操作被拒绝，取消后等待清理确认；超时返回失败，任务树决定是否重试。阶段服务器失联或取消未确认时不会继续派发阶段重试。

职责划分：顶层任务树决定阶段顺序和重试；每车 Nav2 生命周期管理器负责所属节点的 configure/activate/deactivate。默认 R1 模式下，`/mission/stages/*` 由 R1 阶段代理提供，探索停止、恢复探索、补充建图和分配工作在 R1 执行；本地只提供 `/mapping/runtime/*`，执行保存地图、启停定位、发布状态和运行资源快照。资源同步确认后，阶段操作才返回成功。

人工操作在已激活 ROS 工作区的终端执行，与自动任务使用相同接口：

```bash
python3 scripts/ros/manage_stage.py status
python3 scripts/ros/manage_stage.py quiesce
python3 scripts/ros/manage_stage.py save_map
python3 scripts/ros/manage_stage.py start_localization
python3 scripts/ros/manage_stage.py stop_localization
```

`Ctrl+C` 会请求取消并等待确认。人工调用与运行中的任务树共享同一个管理器，应先停止自动任务派发，避免主动停止其正在使用的定位。独立启动管理器使用 `python3 src/edgeai_mission/scripts/stage_manager.py --config <会话目录>/mission-runtime.json`；同一会话拒绝重复管理进程。

操作超时、退出清理时间和状态过期时间在 `src/edgeai_mission/config/stage_management.yaml`，由启动准备写入 `mission-runtime.json`；定位启动预算默认沿用 `fleet_localization.yaml` 的 `startup_timeout_s`。CLI 的 `--timeout` 可单次覆盖操作预算；`--result-timeout` 限制客户端总等待时间。默认状态服务无逐次日志输出。

### R1 通信准备

ROS 跨机通信采用 Zenoh ROS2DDS 桥接；日志使用独立 HTTP 服务按字节增量同步，不占 ROS 话题。SSH 负责部署、启停和状态查询。桥接固定版本为 1.10.2，两端使用不同 DDS 域。生产路由由 `scripts/remote/mission_routes.py` 根据本轮车队生成，只传地图、候选、目标、紧凑车队遥测及必要的导航/阶段 action 和服务；不传原始图像、扫描、TF 或速度话题。

```powershell
.\Start-Autonomous-Mission.ps1 -CheckOnly  # 本地依赖、SSH、远端构建、HTTP和凭据检查
.\Start-Autonomous-Mission.ps1             # 默认 CoordinatorHost=r1，一键启动实验
.\Stop-Simulation.ps1                      # 停止本轮本地执行及所属远端任务

# 推理独立管理；实验启动、停止不会重启或关闭模型。
.\R1-Inference.ps1 Start
.\R1-Inference.ps1 Status
.\R1-Inference.ps1 Stop

# 首次安装或更新远端代码时使用；不需要每轮重复部署构建。
.\R1-Coordinator.ps1 Provision
.\R1-Coordinator.ps1 Deploy
.\R1-Coordinator.ps1 Build
.\R1-Coordinator.ps1 Status
```

默认 R1 DDS 域为199，本地沿用启动脚本的 `DomainId`（默认86），两者必须不同。桥接端口18988，日志端口18989。凭据只放在忽略的 `runtime/r1-bridge.key` 与 R1 用户目录。首次部署后，原入口自动检查就绪状态，启动两端桥接及本轮 R1 协调器；已有其他远端任务时明确拒绝启动，避免抢占。

R1运行顶层协调器、任务执行器和探索/搜寻/救援分配，本地保留感知、目标定位、联合SLAM、导航行为树、恢复和生命周期执行。人工操作与任务树使用相同阶段接口；本地 `session_client.py` 只负责SSH进程启停和HTTP日志回传，不做任务决策。

本机仍运行Gazebo、RViz和原有实时日志终端。本轮全部本地记录及远端可导出的 `.log/.json/.jsonl/.txt` 记录集中在 `tests/results/runs/<session>/`；远端原始副本位于其中的 `edge/<session>/`，任务日志同步到原来的显示入口。`edge-session.log` 记录启停和同步异常，`edge-start.log` 记录远端引导错误，`bridge.log` 记录本地桥接异常。同步按字节续传，断线会提示并重连。凭据、SLAM原始图和原始传感器数据不随日志导出。

Task 2B 的交互、推理和审计操作见 [R1 Task 2B 指南](r1-task2b.md)。`-CoordinatorHost local` 可用于本机开发对照。

任务后台先完成车队上下文、数据执行器和单位服务初始化，再响应
`/mission/tasks/<task>/ready`；执行器收到成功响应后才开始任务树和任务执行计时。
`stage_management.yaml` 的 `task_backend_startup_timeout_s` 与
`task_backend_startup_attempts` 控制初始化的墙钟预算和尝试次数。
启动失败重试前会终止并回收旧后台；重试只发生在尚未执行任何单位行为时，
运行中的导航失败仍由原有任务树处理。

分项检查入口见 [测试指南](../tests/README.md)。完整部署链路的验证以对应会话的运行记录为准。

启动重试配置集中在 `stage_management.yaml`：阶段失败后等待
`task_retry_delay_s=0.5` 个 ROS 秒；生命周期状态每 0.25 个墙钟秒查询，
只读查询 1 秒未响应可重发。恢复代价图由机器人本地等待其配置的 TF 可用后，
通过原生生命周期管理器启动；定位也由原生管理器完成配置和激活。
明确失败后的局部重试间隔为 0.25 秒；尚未返回的启停命令不会重复发送。
定位节点的相同查询/重试配置位于 `fleet_localization.yaml`，
恢复代价图位于 `nav2_common.yaml` 的 `navigation_launch`。

顶层任务阶段可以通过 R1 手动选择，默认使用本地最新会话。

```powershell
.\R1-Coordinator.ps1 Stage
.\R1-Coordinator.ps1 Stage -Stage task2b
.\R1-Coordinator.ps1 Stage -Stage rescue -Session <session>
```

可选阶段为 `mapping`、`target_search`、`rescue`、`task2b`。默认从头运行 `integrated.xml` 中已启用的阶段。手动选择时重建同一棵已注册的任务树，由 `MissionStageEnabled` 跳过所选阶段之前的流程。协调器先停止当前行为树并确认任务取消，再发布 STAGE_STARTED；请求返回 accepted 仅表示已受理。未确认旧任务退出则发布 STAGE_REJECTED。定位后重新建图需新会话，救援要求已完成搜寻，Task2B 要求定位已就绪且本轮启用了 Task2B。操作不会把跳过的救援记作成功。

认证 HTTP 接口为 POST /commands，提交 {"session":"<session>","operation":"start_stage","stage":"task2b"}；查询使用 {"session":"<session>","operation":"stage_status"}。HTTP 层调用同一组 ROS Trigger 服务 /mission/start_stage/<stage> 和 /mission/control/status。这些接口控制顶层任务流程，ManageStage 继续管理资源生命周期。

比赛封存需要显式记录官方阶段起止，各阶段可包含多个内部任务。起止记录和封存包保存在 R1 会话的 `submission/` 下，重复封存返回已有结果。CSV 列名暂按草案定义并在 `manifest.json` 注明。使用前确认本轮地图与目标资源已经同步到 R1。

```powershell
.\R1-Coordinator.ps1 SubmissionBegin -CompetitionStage 1
# 官方阶段结束时，记录截止并封存当时的数据。
.\R1-Coordinator.ps1 SubmissionEnd -CompetitionStage 1 -Reason 'Official cutoff'
.\R1-Coordinator.ps1 SubmissionDownload -CompetitionStage 1
```

阶段 2 和 3 使用对应的 `-CompetitionStage`。先通过任务控制完成停车与交接，并确认本阶段的资源已同步，再封存。封存使用阶段截止时的遥测快照及截止范围内的协调器记录。状态表按本轮 `fleet.localization_robots` 为每台车保留一行，标记缺失、过期或无效位姿。阶段 1 包含地图、目标及车队状态，阶段 2 包含任务分配及救援结果，阶段 3 包含指令、模型输出、任务更新及结果。阶段 2 和 3 也保留车队状态。下载只包含清单中的文件并检查哈希，默认保存到本地会话的 `submission/stage<N>.zip`。

比赛封存以 R1 的任务结果和阶段截止为依据。工作站的 `SessionMirror` 在同步后用本地 Gazebo 真值独立核验逐目标结果，常规检查每 5 秒最多一次，退出时随最后一次同步补查。审计只写 `*-local-audit.json` 和 `*-local-audit.log`，JSON 标为 `local_only`。审计异常只在本地告警，任务继续运行。

车队数量与初始摆放只由场地的 `robots*.yaml` 提供，`robot_count: auto` 在车队任务中使用清单中的全部车辆；任务名单通过 `mapping_robots`、`search_robots`、`rescue_robots` 显式配置。当前集成任务支持1–4台，单项协作救援仍选两台。定位入口使用 `robots` 与 `reused_navigation` 名称列表，不再接受按robot2开关的旧参数；旧的无fleet运行快照也不再补造双车配置。

联合建图入口从任务车队传入 `robots` 和逐车 `initial_priors`，相对起点不再重复写入建图/定位策略文件。`robots_rooms.yaml` 定义 rooms 的车队数量、阶段参与车辆和初始位姿；competition 使用独立的 `robots_competition.yaml`，simple 使用 `robots.yaml`，各场地可分别配置。独立仿真使用 `simulation_real.launch.py robot_count:=N`。

救援停车点由统一派发器按几何和分配规则选择，不再执行任务层预规划及其专属恢复、让路分支；路径规划、同伴退让、自退让与占据脱困仍在每车导航行为树中。调试导航诊断按本轮配置车队建立面板并共享TF缓存。

HTTP 层与指令处理分开：`scripts/remote/log_service.py` 负责鉴权、HTTP及日志增量同步；
`mission_commands.py` 负责任务指令、推理结果校验与提交；`runtime_commands.py` 负责异步生命周期请求。
对外 `/commands` 接口保持不变。

救援导航超时换车统一配置在 `src/edgeai_mission/config/rescue_dispatch.yaml`：
`assignment_navigation_timeout_s` 默认90个ROS秒，覆盖单目标及协作停车点的导航和恢复。
同车对同目标更新停车点不会刷新该预算；已到位进行停留核验的车辆不受此导航超时打断。
超时先取消原导航，确认终态才释放占位；无法确认时保留占位并隔离该车。
随后原车对该目标冷却 `timeout_robot_cooldown_s`（默认30个ROS秒），其他符合指令、几何和可用性约束的车辆可接手。
协作任务保留已到位同伴；显式指定唯一车辆且无替代车时，等待冷却后按原有重试预算再尝试。
事件 `RESCUE_ASSIGNMENT_TIMEOUT` 和 `RESCUE_REASSIGNMENT_READY` 分别表示开始取消和已确认可重新派发。
