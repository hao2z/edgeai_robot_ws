# EdgeAI Robot Workspace

ROS 2 Jazzy / Gazebo 多机器人探索与救援。工作目录为本仓库。车队支持一至三台机器人，按顺序使用 `/robot1`、`/robot2`、`/robot3`，共享 `/map` 和 TF。

默认流程为建图与寻找目标 → 保存地图和位姿图 → 各车接管定位 → 调度单目标和协作目标救援。
集成任务默认使用 SLAM Toolbox 的定位模式，每台车读取同一份冻结位姿图，导航共用保存的栅格地图。
定位后端可在 `src/edgeai_mapping/config/fleet_localization.yaml` 的 `backend` 切换，匹配参数在 `src/edgeai_mapping/config/slam_localization.yaml`。

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\Start-Autonomous-Mission.ps1
```

```bash
bash edgeai.sh build
bash edgeai.sh mission --joint-mapping
```

Windows启动参数在 `Start-Autonomous-Mission.ps1` 顶部；Linux入口运行 `bash edgeai.sh --help`。
默认由 R1 执行任务协调，本机运行仿真、机器人节点及实时监控；推理服务独立启停。
远端状态、手动阶段切换和比赛数据封存使用 `R1-Coordinator.ps1`，见[任务层协调](../../fleet-task-coordination.md)；推理与指令窗口见[R1 Task 2B](../../r1-task2b.md)。

房间场地使用 `-Arena rooms`。WSL 示例为 `bash edgeai.sh mission --joint-mapping --arena rooms`。
场地有 3 个单目标和 2 个协作目标，按 competition 规则救援。
[房间障碍布局](../../../config/arenas/obstacles_rooms.yaml) · [目标与救援规则](../../../config/arenas/targets_rooms.yaml)

障碍房间场地使用 `-Arena obstacle_rooms`，或在 WSL 运行 `bash edgeai.sh mission --joint-mapping --arena obstacle_rooms`。
场地净尺寸 7.2 × 6.4 m，提供三个起点，包含 3 个单目标和 2 个协作目标。
[场地 SDF](../../../src/edgeai_simulation/worlds/obstacle_rooms.sdf) · [起点](../../../config/arenas/robots_obstacle_rooms.yaml) · [目标与救援规则](../../../config/arenas/targets_obstacle_rooms.yaml)

在场地的 `robots_*.yaml` 中，`robot_count` 设置车队总数，`mapping_robot_count` 设置参与建图的车数。错位隔间默认启用三车救援，`mapping_robot_count: auto` 仍由启动参数选择一台或两台建图。实验性三车联合建图可设置 `robot_count: 3` 和 `mapping_robot_count: 3`。协调器从整个已定位车队派发救援，每个协作目标使用两台车。

手动导航使用 `Start-Navigation-Test.ps1`（如需确认实际专项入口，见[Windows入口](../../windows-entrypoints.md)）或：

```bash
bash edgeai.sh navigation
```

## 日常维护入口

| 事项 | 唯一主要入口 |
|---|---|
| 安装与启动 | [Linux上手](../../linux-quickstart.md)、[Windows入口](../../windows-entrypoints.md) |
| 任务、分配、机器人职责 | [任务层协调](../../fleet-task-coordination.md) |
| 导航策略与调参 | [分用途导航配置](../../navigation-task-profiles.md) |
| 验证方式 | [测试说明](../../../tests/README.md) |

比赛原文保存在 `docs/competition/`；专题资料与历史记录见[文档索引](../../README.md)。
单机全流程的最新验证限制见[命名空间验证记录](../../native-namespace-validation.md)。

源码按职责放在 `src/edgeai_mapping`、`edgeai_exploration`、`edgeai_navigation`、`edgeai_mission`、`edgeai_perception`、`edgeai_simulation`、`edgeai_robot_description` 和 `edgeai_navigation_rviz`、`edgeai_mission_control`。
`scripts/` 负责环境与启动；`runtime/`、`tests/results/` 保存本地状态和运行证据，不提交。

不再维护独立AUTO探索模式或Explore Lite分支。探索器只产生候选，由任务层派发导航；手动导航和专项运动测试保留。
