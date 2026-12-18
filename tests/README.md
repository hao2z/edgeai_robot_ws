# 测试

只运行本次修改涉及的检查，不要求每次全量回归或完整仿真。默认 quick 已从八个模块缩为执行槽和分配规则两个模块；它不再连带跑配置与时钟检查。

| 修改范围 | 最小验证范围 |
|---|---|
| 注释、文档、参数排序 | diff 检查；不运行行为测试 |
| 单个参数值 | 配置能加载；需要时人工运动观察，不固定断言具体数值 |
| 继承规则、配置格式 | `--profile config`，或直接选择受影响方法 |
| 前沿/救援分配、车队成员变动 | `--profile allocation`，只选涉及模块 |
| 单车/协作救援的派发、停车与停留判定 | `--profile rescue`；涉及任务树或 action 时再跑 `--profile ros-rescue` |
| LLM 提示词、计划字段、增量合并 | `--profile task2b` |
| ROS 中的任务热更新 | `--profile ros-task2b`，不经过建图和定位 |
| SSH/日志传输/指令 HTTP | `--profile remote`，只选涉及模块 |
| action 取消、退让、接管接口 | `--profile ros-smoke` 中相应方法 |
| 分布式路由、资源同步、日志镜像 | `--profile deployment` |
| 独立SLAM、扫描交换、图导出及重新加载 | `--profile ros-mapping`，显式运行隔离ROS/Zenoh测试 |
| 启动、生命周期、跨阶段交接 | 对应 ROS 契约；关键里程碑再跑一次图形仿真 |

不要因改动普通配置而重复跑时钟测试。发现旧测试依赖已删除模块时，只维护当前变更需要的契约，避免为跑通无关旧流程补造环境。不要新增固定日志文本、XML节点顺序、内部字段数量等实现镜像断言；优先检查是否丢任务、重复派发、未确认取消就接管、错误成功或无限等待。已移除混合多个历史流程的 `ros-tasks` 大范围入口；任务改动按具体模块显式选择。

```bash
bash edgeai.sh test                         # 快速检查，无ROS节点
bash edgeai.sh test --profile ros-smoke     # 导航接口、退让和任务接管
bash edgeai.sh test --profile deployment    # 当前分布式部署的轻量契约
bash edgeai.sh test --profile rescue        # 救援派发、替补和停留判定（无ROS节点）
bash edgeai.sh test --profile ros-rescue    # 真实任务树驱动的救援 action（隔离ROS域）
bash edgeai.sh test --profile ros-mapping   # 隔离域验证扫描、图和冻结交接
bash edgeai.sh test --list                  # 查看选择
bash edgeai.sh test test_navigation_authority # 单独指定模块
```

ROS测试使用独立域，默认197，不启动Gazebo或停止用户仿真。启动完整仿真验证时使用任务或运动测试入口；不要将模拟后端测试当作真实运动成功。

救援测试的夹具需要模拟真实运行时提供的输入：R1 阶段管理器发布的 `/mission/stages/state` 成员状态、`/robotN/runtime/set_enabled` 服务，以及 `prepare_mission` 从场地 `rescue_rules` 合并的半径、偏移和容差。救援流程改动后，先确认这些夹具仍与实际输入一致，再判断失败是否来自产品代码。

维护边界：

- 快速组只检查执行槽和分配规则；配置、时钟、部署及ROS按改动范围显式选择。
- ROS组检查实际action/service的接单、取消、终态、超时、退让及任务交接。
- 感知、建图、控制器专项仅在对应模块变化时运行。
- 全程仿真用于阶段性验收，结果留在 `results/runs/`，不复制到多份文档。

R1、阶段管理和比赛封存的检查按改动显式选择 `tests/` 下的模块。本地合同检查使用模拟 SSH、本机 HTTP 或隔离 ROS 域。部署后的运行时导入检查仅在提供 `EDGEAI_REMOTE_IMPORT_ROOT` 时运行。跨主机链路和整场任务的验证以对应会话的运行记录为准。
统一入口支持 `tests/exploration`、`deployment`、`simulation`、`perception` 中的唯一模块名，例如
`bash edgeai.sh test test_mission_localization`；不使用全目录自动发现作为默认回归。

人工选点、转向、恢复和协作专项见 [Windows 入口](../docs/windows-entrypoints.md)。
