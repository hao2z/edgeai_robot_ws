# 赛前代码导览与准备状态

> 准备期快照。比赛后的架构与成果见 [终版技术总结](../final-report.md)。

核对日期：2026-12-15；面向12月18日（周五）比赛。源码基线为 `9005127` 加当前工作区修改。
已补充核对12月14日邮件及更新版规则书；比赛为09:00–12:00在R1，所有队伍09:00参加说明。具体本队预约时段未在本次核对。
本次不连接、启停或移动实体机器人，也不改变已取得较好实测结果的控制参数。

## 先读哪部分

建议按“配置 → 启动 → 阶段树 → 单车执行 → 证据”的顺序阅读。

| 要回答的问题 | 源码入口 |
|---|---|
| 本轮用了谁、在哪里启动、找哪些目标 | `config/arenas/real_test.yaml` |
| 域号、桥和R1位置 | `config/deployment.yaml`、`config/robot_hosts.json`、`src/edgeai_hardware/config/hardware_interfaces.yaml` |
| 一条命令如何完成部署启动 | `Start-Physical-Mission.ps1`、`Deploy-Physical-Mission.ps1` |
| 运行配置如何生成 | `scripts/ros/prepare_session.py` → `prepare_navigation_runtime.py`、`src/edgeai_mission/scripts/prepare_mission.py` |
| 谁决定下一阶段 | `src/edgeai_mission/src/mission_coordinator.cpp`、`src/edgeai_mission/config/integrated.xml` |
| 谁启停机器人节点 | `src/edgeai_mission/edgeai_tasks/stage_runtime.py`、`src/edgeai_runtime/scripts/robot_agent.py` |
| 谁派目标、处理失败 | `src/edgeai_mission/edgeai_tasks/exploration.py`、`fleet_rescue.py`、`mixed_rescue.py` |
| 谁拥有唯一导航控制槽 | `src/edgeai_navigation/scripts/navigation_authority.py` |
| 为什么转向、减速或恢复 | `src/edgeai_navigation/config/`、`src/latest_tf_rotation_shim.cpp`、`src/occupied_escape.cpp`、`src/navigation_bt_nodes.cpp`（后三者均在navigation包） |
| 英文怎样变成任务 | `scripts/llm/task2b-prompt.txt`、`task2b-example-request.json`、`task2b-console.py` |
| 如何判断完成及提交结果 | `scripts/remote/submission_records.py`、会话目录中的任务事件及救援证据 |

## 主机与目录边界

```mermaid
flowchart LR
  PC[Windows / WSL：配置、部署、监控] -->|SSH部署与管理| ROB[各机器人：硬件适配、SLAM、Nav2、管理器]
  PC -->|SSH部署与管理| EDGE[R1：协调器、分配、地图中枢、LLM、结果导出]
  ROB <-->|各车独立DDS域，经Zenoh桥| EDGE
  EDGE -->|监控桥与HTTP日志| PC
```

- 机器人原驱动环境仍独立保留；原硬件域为 Bashful 0、Grumpy 5、Dopey 3、Happy 2。
- 本项目部署到机器人 `~/team_code/TeamPlaceHolder/`，包含 `project/`、`environment/`、`runtime/` 和环境入口。不把原驱动工作区当成本项目源码目录。
- `hardware_adapter.py` 做域间话题、帧名和控制适配；项目闭环驱动为 `edgeai_hardware`，按轮编码器反馈执行前馈加PI。必须只有一套最终电机控制源。
- R1项目位于容器内 `/opt/edgeai/project`；协调器会话配置记录其运行日志路径。主机管理入口位于 `~/edgeai-coordinator/`，不要混淆主机和容器路径。
- 本地 `runtime/sessions/physical/<session>/` 保存准备资源及同步日志；`runtime/robot-hardware/`、`robot-services/` 保存逐车启动结果。
- 应用域由部署配置及每车身份确定；协调器域196、监控域194。不要把域号、SSH登录、桥连通和节点就绪当成同一件事。
- 本地配置、会话快照、远端源码和已加载动态库是四种状态。修改本地文件不代表活动进程已更新；C++及新增文件需要构建。

## 从启动到完成

1. `Start-Physical-Mission.ps1` 准备资源、执行预检，检查并停止旧任务，再按需部署、启动硬件及机器人服务、R1任务与本地监控。
2. `robot_agent.py` 是每车profile的实际进程所有者；R1请求启停，不在监控电脑上替机器人跑导航。
3. 建图：一或两台车独立SLAM，R1的 `distributed_mapping_hub.py` / `slam_scan_router.py` 组合参考地图与扫描。探索候选由exploration包生成，任务层分配。
4. 感知：`aruco_targets.py` 使用图像、内参、TF识别定位；目标与来源地图关键帧绑定，交接时冻结地图相关成果。
5. 定位：`mission_localization.py` 负责保存图、初值、生命周期与收敛检查；当前后端为SLAM Toolbox。`FreshLocalization` 用全地图激光匹配产生初值，再交局部定位，不是直接把最高分当作最终定位质量。
6. 救援：任务层选择机器人及目标附近停车点；Nav2规划、Shim对齐、RPP跟踪，经平滑器及Collision Monitor输出速度；硬件适配与闭环驱动执行。
7. Task2B：R1 LLM解析原始英文，自动校验与合并成计划，再由同一救援执行器完成。语法约束不保证语义正确。当前默认关闭思考。
8. 救援成功看距离、静止与连续停留证据；真机没有Gazebo真值文件是预期情况，不能把“系统判定成功”当成外部位置准确性证明。

正式第一阶段对应代码的 `mapping` 加 `target_search`；代码 `rescue` 对应正式第二阶段，`task2b` 对应正式第三阶段。

## 规则与实现核对

依据：[12月14日更新规则书](KTH_EdgeAI_Final_Competition_Rulebook_Updated.docx)、[资料索引及最新邮件要求](README.md)。

| 官方要求 | 代码对应与赛前确认 |
|---|---|
| 四台可用；一或两台探索，其余保持起点 | fleet名单与各阶段名单分开；`real_test.yaml` 已是决赛四车配置（官方起点、`arena_frame: organizer`，robot1建图、四车救援） |
| 未知场地自主探索、统一地图及目标定位 | mapping、exploration、perception及R1中枢已接入；正式未知场地不得用测试地图替代首轮探索 |
| 地图、目标、四车状态可供Edge规划软件使用 | 通过遥测与资源接口使用，不只是RViz画面；提交应包含四车 |
| 单车≤0.5m、协作两车各≤0.7m，连续静止10秒 | `competition_targets.yaml`及真机场景规则对应；不要沿用开发缩短停留设置 |
| 英文原指令、Edge推理、自动执行 | R1推理与Task2B接口；不得人工改写解析结果、分配机器人或补算坐标 |
| 新虚拟目标、增援、修改要求 | `instruction_plan.py` / `instruction_updates.py` 与 `mixed_rescue.py`；真实目标名须按官方ID映射 |
| 阶段数据冻结后导出，不手改 | `SubmissionBegin/End/Download`及submission模块已实现；须确认正式操作时点和最终文件格式 |
| 安全停止、不得故意碰撞 | 控制权仲裁、取消确认、Collision Monitor、看门狗；unchecked恢复在真机被禁止 |
| 阶段时间与评价 | 新版统一6/8/8分钟；准备/转换/提交及获批恢复不计入。改为7项L0–L3评价，不再使用100分制 |

新版还明确：场地约3–4米跨度；第三阶段约1–2项任务，可涉及必经点、优先级、顺序及动态更新。现有导航任务与依赖表达不自动等同于所有这些语义已验收。对已救援目标的新指令必须生成独立第三阶段任务记录，并在指令生效后重新满足停留条件。该语义需与当前以target_id组织的任务记录专项核对。

代码中的600秒、3600秒等任务容错预算不是官方比赛限时；不能把任务超时配置当作已满足正式阶段计时。
阶段切换、官方计时和封存是不同操作，不能只切换 `Stage` 就认为已记录官方起止。

提交包实现的文件列表：

| 阶段 | 自动导出文件 |
|---|---|
| 1 | `map.pgm`、`map.yaml`、`targets.csv`、`robots.csv` |
| 2 | `task_allocation.csv`、`rescue_results.csv`、`robots.csv` |
| 3 | `instructions.json`、`llm_outputs.json`、`task_updates.json`、`rescue_results.csv`、`robots.csv` |

官方目录使用DICT_4X4_50、黑框边长0.16m；S1/C1/S2/S3/S4/C2/C3/S5/S6/C4分别为ID 1至10。
当前真机目标子集是8、10；比赛前按现场目标修改，不预填目标位置。

## 常用操作的职责

以下只给入口；`<session>`替换为本轮确切会话名，勿直接复制占位符执行。

```powershell
.\Start-Physical-Mission.ps1 -Scene <比赛场地配置路径>
.\R1-Coordinator.ps1 Stage -Session <session> -Stage status
.\R1-Coordinator.ps1 Stage -Session <session> -Stage rescue
.\R1-Coordinator.ps1 Stage -Session <session> -Stage task2b
.\R1-Coordinator.ps1 SubmissionBegin -Session <session> -CompetitionStage 1
.\R1-Coordinator.ps1 SubmissionEnd -Session <session> -CompetitionStage 1
.\R1-Coordinator.ps1 SubmissionDownload -Session <session> -CompetitionStage 1
.\Stop-Physical-Mission.ps1 -Session <session> -Robots robot1,robot2,robot3,robot4
```

- 完整启动默认部署；`-NoDeploy`仅在确认远端代码与库一致后使用。
- `ResumeFrom`复用旧地图等成果，默认依赖连续里程计且车辆未被搬动；`FreshLocalization`支持重新匹配，但必须保留来源会话的场地坐标参考系。此恢复只在比赛获准时使用。
- `Stage restart`是原会话协调器恢复，不等于重启全部机器人；`restart_navigation`才是单车导航重启入口。
- `Start-Mission-Monitor.ps1`只负责监控；关闭监控不等于结束任务。
- `Stop-Physical-Mission.ps1`默认保留硬件。比赛收工的最终清理按组织方手册执行，不能误以为该命令清理了全部部署文件。
- `Start-Robots.ps1`当前默认只选robot4；完整任务由场地名单传入机器人。手工操作务必显式写 `-Robots`。

## 最近记录说明了什么

| 事项 | 当前可确认结论 |
|---|---|
| 实测成果 | 会话 `physical-20261215-124421-628` 的虚拟目标100000有双车10秒停留成功证据；后续整个会话被取消，不应把最终会话失败等同于该任务失败 |
| 全局定位 | 同一会话两车都有接受的全局匹配结果；外部位置误差仍需现场核验 |
| 724重复脱困 | 已新增 `FreshDriveOnHeading`，每次动作启动重读端口；已编译，尚无专门的同一节点双次参数接收回归证据 |
| Shim | 碰撞与TF异常不再直接交RPP；本地源码、远端部署和动态库加载需分别确认 |
| 虚拟任务KeyError 8 | 已加入指令目标过滤；后续虚拟任务完成，不能再一概列为未修复阻塞 |
| 同伴名称 | 新会话生成配置已由robot2改为实际robot4；非连续机器人名已支持，仍应检查生成文件中的所有peer话题 |
| 续跑场地参考系 | 保留旧 `mission-reference.json` 的修复已在源码；不要拿修复前的坐标结果证明该修复已验收 |
| 末次启动失败 | `latest-physical-session.json`指向12:51硬件超时的启动尝试，而 `latest-session.txt`仍指向12:44运行会话；“最新启动”与“最新已运行”不同 |

## 冗余与遗留检查

没有发现已删除的 `simulation_monitor`、`simulation_probe`、`stage_proxy`、`simulation_coordinator`、`prepare_physical_monitor` 仍被当前源码引用。

| 项目 | 判断与处理 |
|---|---|
| Start-Robots / Start-Robot-Services / 完整任务入口 | 分别管理硬件、桥与agent、完整任务，不是可直接合并的重复实现 |
| 真机与远端仿真入口 | 共用资源生成、任务树和管理协议；场景所有权不同，保留包装层合理 |
| 官方驱动与项目闭环驱动源码 | 原环境保留用于交接；源码共存不等于允许两个电机控制器同时运行 |
| 普通、occupied、unchecked恢复 | 安全条件不同，不能按名称相近删掉；真机unchecked拒绝是预期 |
| DWB、MPPI、RPP配置 | 候选控制器，不是同时运行三套控制；比赛冻结RPP，暂不删除其他对照实现 |
| 历史说明 | `docs/project-status.md`为11月快照；`task-workflow.md`含旧双车AMCL与“仅robot1/2”段落，不能当作当前部署依据 |
| Windows入口文档 | 已修正Start-Robots默认四车的过期描述，当前默认robot4；正式操作显式指定车队 |
| 同伴就绪检查 | `wait_mapping_runtime.py`仍仅检查建图成员，未证明全部待机同伴位姿和障碍层已就绪 |
| 临时文件 | 根目录 `start-task2b-5.log`、runtime输出及下载附件不属于运行源码；不要混入代码提交 |
| 工作区状态 | 上午提交9005127之后仍有未提交修复，新增FreshDrive头文件也未跟踪；仅回退该提交会丢失后续修复 |

## 周五前收尾顺序

本次针对提交包、会话恢复、导航配置、目标策略和指令计划运行54项检查，全部通过；日志保存在 `runtime/precompetition-audit-tests.log`。这验证代码合同与导出实现，不等于完成四车现场验收。本次没有新建真实任务或启动推理服务。

1. 保存已取得较好效果的源码、生成配置、模型版本及代表性成功日志，形成可恢复的比赛版本；完成提交，核对远端同步版本。
2. 用独立场地配置写明四车角色、现场起点、目标子集、10秒停留和地图面积门槛，不覆盖成功测试配置当作唯一备份。
3. 按已确定的6/8/8分钟组织阶段；确认冻结/导出时点、最终数据格式、坐标系及恢复接口。12月14日邮件称这些技术材料另发，本次尚未找到后续邮件。
4. 只补关键短验证：重复脱困参数、续跑坐标参考系保留、非连续车队生成、四车提交包完整性。无需因整理文档重跑整场或移动真机。
5. 导航策略保持已测试选择。当前RPP碰撞预测关闭，主要依赖实时减速与其他保护；这是已知可靠性边界，不在临赛整理中未经验证翻转参数。

结论：双车核心功能已有实机依据，代码具备比赛组织基础；四车正式配置、阶段封存及最终版本冻结仍需明确完成。成功双车任务不等于四车未知场地全流程已经验收。
