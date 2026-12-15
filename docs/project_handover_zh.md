# KTH EdgeAI Robotics Challenge 项目交接

**更新日期 2026 年 12 月 13 日（斯德哥尔摩）**  
**仓库** [hao2z/edgeai_robot_ws](https://github.com/hao2z/edgeai_robot_ws) · **本方分支** `zyq`

## 当前结论

小练习场已有单车建图交接、四车救援和 Stage 3 动态改派的分阶段演示。队友提供的 `obstacle_rooms` 大图约 7.2 × 6.4 m，包含三个普通目标和两个协作目标。本方在大图上尚未完成 Stage 1 → Stage 2 端到端验收。最近的大图 Stage 2 用队友 R1 导出的冻结地图和五个目标，在 360 仿真秒内独立验收通过 3 项。后续开发和测速集中在 `zyq`，队友分支与共享 R1 Coordinator 保持原部署。

## 比赛要求和部署资料在哪里

以下相对路径从本文件所在的 `docs/` 目录计算。`resources/` 和真机资料目录与 `edgeai_robot_ws/` 同级，交接时请一起移交。

| 资料 | 位置与用途 |
|---|---|
| 决赛规则书 | [KTH_EdgeAI_Final_Competition_Rulebook.docx](../../resources/KTH_EdgeAI_Final_Competition_Rulebook.docx)。查看决赛三阶段任务、评分与验收。手头这份为邮件发布的草案，比赛前核对主办方后续修订。 |
| 中期任务说明 | [KTH_EdgeAI_Midterm_Check_Task_Description.docx](../../resources/KTH_EdgeAI_Midterm_Check_Task_Description.docx)。用于复现历史中期任务和理解旧日志。 |
| 初版规则与仿真入门 | [初版规则 V0](../../resources/Edge_AI_Robotics_Challenge_Rulebook_V0.docx) · [初始仿真和 SLAM 指南](../../resources/Initial_Robot_Simulation_and_SLAM_Guide.docx) · [官方资源页](https://dongjw-hit.github.io/kth-edgeai-robotics-challenge/resources.html)。 |
| 真机部署包 | [部署包 README](../../Robot%20testing%20materias%20updated/README.txt) · [2026-12-11 真机部署指南](../../Robot%20testing%20materias%20updated/KTH_Robot_Deployment_Guide_Verified_2026-12-11.docx)。部署时保留完整目录，包括脚本、各车依赖锁文件和测试示例。原始 ZIP 同样位于仓库上一级。 |
| 真机联网与驱动 | [KTH Canvas 网络与 SSH 指南](https://canvas.kth.se/courses/52587/pages/network-setup?module_item_id=1052821) · [参考硬件包](https://github.com/KTH-CAS-UAV/robp_robot/tree/fa66fc66bdce2ff77c77c54005ce7c7d8f5bcab4) · [速度控制和里程计参考](https://github.com/andrearitossa/grumpy)。 |
| 预约与接入 | [R1 Edge Node 预约表](https://docs.google.com/spreadsheets/d/1bb-KnbGfjV84lfNEMUTkkBSPQitMjRiztLFYHlp6MtQ/edit) · [真机测试预约表](https://docs.google.com/spreadsheets/d/1LHAy6YbSRoix2wcgBuLyOQBuBkFyeXr_lG0jLp_XuVc/edit)。接入凭据通过队内渠道交接。 |
| 本方实现和环境 | [仓库 README](../README.md) · [Pixi 环境定义](../pixi.toml) · [决赛本地实现方案](final_local_implementation_zh.md) · [大图实测与 R1 对接](stage2_ab_zh.md)。 |

## 代码和数据流

| 模块 | 入口与职责 |
|---|---|
| Stage 1 探索与定位 | `scripts/run_task1.sh`。以 SLAM Toolbox、Nav2 和 ArUco 检测实现自主探索；到时停车，冻结地图、目标及车队状态。主要模块是 `task1.py`、`mission.py`、`stage1.py`。 |
| Stage 2 救援 | `scripts/run_stage2.sh`。校验地图和目标交接包，定位四台车，再分配车辆、规划停车和验收驻留。大图测速用 robot1–3 救援、robot4 待命。主要模块是 `stage2.py`、`stage2_rescue.py`、`stage2_policy.py`。 |
| Stage 3 动态救援 | 沿用 Stage 2 入口，通过 `--stage2-run` 和 `--stage3-fixture` 恢复已完成状态并执行改派。主要模块是 `stage3.py`，当前可复现路径使用历史模型输出。 |
| R1 对接与评分 | `stage2_benchmark.py` 可导入原生冻结地图和目标，并保留来源哈希；已验证捕获派单可在本方执行。实时 R1 派单及两版同并发策略的完整对比仍待联调。 |

Python 模块位于 `src/edgeai_autonomy/edgeai_autonomy/`。Stage 1 的 `part1/handover.json` 记录地图和目标文件、SHA-256、阶段时间与停车状态。同目录可查看 `map.yaml`、地图图像、`targets.json`、`targets.csv`、`robots.csv`。下游支持读取经确认停车且校验通过的 `partial` 包。仿真真值用于摆位和独立评分，导航使用传感器、定位和冻结观测。

## 实测进度

| 项目 | 实测结果 |
|---|---|
| Stage 1 · 小练习场 | 历史演示找到两个目标，自由空间采样覆盖 100%，停车并冻结。因探索尚未宣告完成，交接包仍为 `partial`。 |
| Stage 1 · 大图 | 三轮均未完整通过，最高覆盖 **49.54%**。最新一轮在 **245.52 仿真秒**结束，覆盖 **27.17%**，确认目标 4，独立轨迹没有静态或车间轮廓重叠。主要失败原因是连续导航失败。 |
| Stage 2 · 小练习场 | 历史两目标验收通过，**182.766 仿真秒**，零碰撞。 |
| Stage 2 · 大图单目标 | 同一 R1 派单下由 robot3 完成目标 4，接单到完成 **72.93 仿真秒**，独立轨迹确认驻留 **10.34 秒**，零碰撞。该结果只计单目标重放。 |
| Stage 2 · 大图五目标 | 本方派单，使用队友冻结包和相同四车摆位。加入全局规划邻车障碍层后，由 **1/5 提升到 3/5**。最新轮在 **360 仿真秒**截止，墙钟 **194.30 秒**（含启动和退出），零碰撞。目标 4、1、2 于 **86.28、167.95、358.58 秒**完成。目标 3 尚未派单，目标 6 在截止时中断。 |
| Stage 3 · 演示 | 基于 L4 历史输出的动态改派演示已通过。现场实时推理、通信和整场集成仍需验收。 |

大图 Stage 2 的主要时间瓶颈是协作目标 2。派单到完成用时 **190.63 仿真秒**，两辆车停妥相差 **97.60 秒**。已有修正包括邻车旁直行腾挪、基于车体轮廓的路径预留、对进场偏差更宽容的停车点，以及全局规划对实时邻车的绕行。

## 接手后如何运行

在仓库根目录执行。运行脚本需要已配置 Pixi 环境和已经构建好的 `install/setup.bash`。Gazebo 和 RViz 默认开启，仿真默认请求 2 倍速。每轮使用新的输出目录，上一轮退出后再启动下一轮。

```bash
./scripts/run_task1.sh --output "artifacts/handover_s1_$(date +%Y%m%d_%H%M%S)"

./scripts/run_stage2.sh \
  --handover artifacts/stage1_priority_20261212_c/part1 \
  --output "artifacts/handover_s2_$(date +%Y%m%d_%H%M%S)"
```

- 小练习场三阶段演示及历史输入见 [队内演示指南](final_team_demo_zh.md)。
- 大图需要队友 SDF、标记模型、车队配置、起点记录和冻结包，详见 [大图测试与 R1 对接](stage2_ab_zh.md)。大图独立测速可用 `--local-dispatch`，这一模式使用本方派单。
- Stage 1 看 `result.json` 和 `part1/events.jsonl`。Stage 2 看 `result.json`、`stage2/task_allocation.csv`、`stage2/rescue_results.csv` 和 `stage2/rescue_events.jsonl`。比较速度时用仿真秒，墙钟另列。
- 真机仅做过 Bashful 驱动、闭环与初步建图调试。详见 [Bashful 调试记录](bashful_mapping_zh.md)。本地仿真脚本的 DDS 回环配置用于单机，跨机器人和 R1 部署要单独验证发现与通信。

## 交接时优先确认

1. **把工作区和证据一并移交。** 交接时 `zyq` 有尚未提交的修改，`artifacts/` 也不随普通 Git 推送传输。接手人需要拿到实际代码改动、大图资源、冻结包和关键运行目录，不能只依赖远程分支。
2. **先复现本方大图 Stage 2。** 核对无碰撞和 10 秒驻留，以目标 2 前后车的路线、发车间隔与入位时间定位耗时，再测五项是否能在同一预算内完成。
3. **补齐 Stage 1 的大图交接。** 从连续导航失败前的快照复盘前沿可达性和转向受限位置。拿到本方完整冻结包后，用同一批文件重跑 Stage 2。
4. **分开验收实际部署。** 本地闭环稳定后，再安排实时 R1 派单、Stage 3 在线推理及四台真车测试。

### 应随交接保留的产物

| 用途 | 本机目录 |
|---|---|
| Stage 1 第三轮及冻结诊断 | `artifacts/stage1_ab_zyq_20261213_131956/` |
| Stage 2 目标 4 同派单测速 | `artifacts/stage2_ab_zyq_target4_20261213_134510/` |
| Stage 2 五目标最新验收 | `artifacts/stage2_ab_zyq_full_20261213_135044/` |
| 大图资源、R1 记录、冻结包和测试配置 | `artifacts/stage2_ab_protocol/` |

## 交接任务：继续对比本方与队友的速度

**范围为 Stage 1 和 Stage 2。** 本方改动放在 `zyq`，队友版本用原生入口跑作基线。先让本方在大图完成验收，再安排两版复测。需要 R1 时在预约时段使用现有 Coordinator。

| 阶段 | 对齐条件与计时 |
|---|---|
| Stage 1 | 从同一大图、四车实际起点和未知地图开始。从阶段启动计到停车、冻结并导出可校验的地图和目标。分开记探索、目标搜索和导出时间，按同一套覆盖率、目标位置与朝向、碰撞规则验收。记录实际参与建图和搜索的车辆数。本方单车与队友多车的结果只能用来比较整套部署。 |
| Stage 2 | 两版用同一份冻结地图和五个目标，校验哈希。统一四车起点、robot1–3 救援、robot4 待命、10 秒驻留，使用同一个外部 R1 Coordinator 和相同的并发约束。从正式启动救援计到最后一个目标通过驻留。分开记派单等待、导航、进场、邻车等待、驻留和重试。 |

两版默认开 GUI、请求 2 倍仿真，分别保存产物并记录仿真秒和墙钟。五项目标均通过独立验收后再比较整场速度；有失败的一轮记录通过数、截止时间和卡点。

**现有参考值**为本方目标 4 从同一派单到完成用 72.93 仿真秒，队友原生运行中该目标用 119.20 仿真秒。队友当时还有其他目标并发执行。本方五目标实测采用本地派单，360 秒通过 3/5。两条记录可用来定位耗时，完整的同条件速度对照仍待完成。详见 [大图实测记录](stage2_ab_zh.md)。

## 远程 R1 Edge Node 登录与使用

邮件提供的 GPU 容器地址为 `130.237.11.123`，主机资源为 worker-05 上的 NVIDIA L4。它与每台机器人上的主机通过网络通信。机器人本机运行硬件驱动、里程计和控制；R1 可运行 Coordinator 与模型推理服务。

在笔记本终端登录。SSH 默认端口为 22。

```bash
ssh root@130.237.11.123
```

按终端提示输入主办方邮件中的 root 密码。队友另建了账户 `ypfree`，可以用下面的入口，但其 SSH 登录密码需要向账户创建者确认。之前提供的是 sudo 密码，不能据此认定 SSH 密码相同。

```bash
ssh ypfree@130.237.11.123
```

首次连接会显示主机指纹，向队友核对后确认。密码通过原邮件或队内渠道交接。若连接超时，检查当前网络到该地址的可达性。

登录后先查看现有环境和使用状态。

```bash
hostname
whoami
nvidia-smi
ls -l /root/check_gpu_python.sh
bash /root/check_gpu_python.sh
docker ps --format 'table {{.Names}}\t{{.Status}}\t{{.Ports}}'
```

GPU 检查脚本的路径来自主办方邮件，执行前确认文件仍存在；普通账户可能需要适当权限。容器内的软件与部署可能更新，以现场结果为准。此前测试时已有 `edgeai-coordinator-dev` 服务，以及用于仿真的 `edgeai-simulation-benchmark` 容器，前者提供外部 Coordinator。仅能 SSH 登录还不足以证明机器人与 Coordinator 的 ROS 通路正常。

本轮对照使用的 Zenoh 入口为 `tcp/130.237.11.123:18988`，此外还有受鉴权的会话控制接口。后续联调需从队友当前部署中获取控制地址、密钥文件位置、ROS Domain 和桥配置，确认每台车的独立运行时及会话名称。大图配置和动作接口线索见 [Stage 2 对接记录](stage2_ab_zh.md)。

开始使用 GPU 前核对预约表、运行会话及实际 GPU 占用。先检查依赖是否已有，团队工作放入独立目录并保存代码、模型和结果；测试结束停止自己启动的应用。12 月 13 日本轮专用仿真容器已关闭，原有 Coordinator 服务保持运行。当时的每小时检查与自动重跑任务也已删除，接手人需自行安排后续测试时段。
