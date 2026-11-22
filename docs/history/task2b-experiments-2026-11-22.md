# Task 2B：2026-11-22 推理与执行实验

以比赛规则书 V0 §6.8 为基准，另外构造两条指令，覆盖独立目标、部分依赖、协作优先和明确排除目标。比对时把任务 ID 映射为物理目标，逐一核对目标全集及每个目标的直接前置条件，不比较 JSON 数组顺序。T1/T2/T3/TC1 分别是 1/2/3/10。

| 指令 | 预期任务图 | 对应计划 |
|---|---|---|
| First rescue T2. After T2 is completed, rescue T1 and T3. Finally, after both T1 and T3 are completed, use two robots to cooperatively rescue TC1. | T2 → {T1, T3} → TC1 | `competition_dependencies.yaml` |
| Rescue T1 and T3 independently, in parallel if robots are available. Rescue T2 only after T1 succeeds. No cooperative rescue is requested. | T1 → T2；T3 独立；无 TC1 | `competition_parallel_then_t2.yaml` |
| 先用两台机器人协作救援 TC1。TC1 成功后，再救援 T2。不要安排 T1 或 T3。 | TC1 → T2；无 T1/T3 | `competition_cooperative_first.yaml` |

R1 NVIDIA L4，llama.cpp `b12619`，Q4_K_M，温度 0，统一 JSON Schema。表中时间是请求到响应的墙钟时间；括号内是生成 token，含思考。旧提示只列目标及其 ID；新提示说明目标字典不是任务清单，要求只输出显式救援的目标，并给出排除示例。

| 模型与提示 | 比赛原例 | 并行后 T2 | TC1 先行 |
|---|---|---|---|
| 8B 旧提示，不思考 | 对，3.37 s (151) | 多派 TC1，2.96 s (135) | 多派 T1 和 T3，3.05 s (140) |
| 8B 旧提示，思考 | 对，14.35 s (676) | 多派 TC1，19.93 s (938) | 旧客户端 120 s 超时，无计划 |
| 8B 新提示，不思考 | 未测 | 对，2.44 s (106) | 对，1.78 s (79) |
| 8B 新提示，思考 | 对，21.19 s (995) | 224.30 s 耗尽 8192 tokens，无计划 | 对，11.78 s (379) |
| 14B 新提示，思考 | 对，23.11 s (618) | 对，42.17 s (1119) | 对，22.26 s (583) |

14B 是这组实验中采用的默认配置。上下文 16384 tokens，示例请求允许生成 8192 tokens，不另设思考上限；客户端给 480 s。三条指令样本只能验证这三例。旧提示的错误说明合法 JSON 仍可能错解任务。执行入口校验目标 ID、依赖引用及环路；本实验另以预期任务图核对原始输出，错误或截断输出未派发。任意新指令的自动语义审批未接入。

三份 14B 原始输出均通过计划加载器，并在真实 ROS 2 协调器、行为树和任务 Action 中走到终态。此组用测试替身提供单位行为结果，不启动 Gazebo。观测到的批次分别为 `[2] → [1,3] → [10]`、`[1,3] → [2]`、`[10] → [2]`。另测部分成功：只有部分目标完成时，未满足的成功依赖继续阻止后续派发。可在 WSL 从仓库根目录运行：

```bash
bash scripts/ros/ros-command.sh env ROS_DOMAIN_ID=197 python3 tests/exploration/test_mission_ros.py \
  MissionROS.test_task2b_competition_plans \
  MissionROS.test_task2b_batches_parallel_targets_and_respects_success_dependencies -v
```

默认使用仓库中的 YAML。设置 `EDGEAI_TASK2B_TEST_PLANS` 指向包含同名计划的目录，可复核模型输出。

Gazebo 首次启动因 GUI 无法创建 OpenGL context 中断。后续改用软件渲染、关闭 Gazebo GUI、保留 RViz，运行 competition 场地、双车联合建图、RPP、性能模式。真实运动结果与上述 ROS 调度结果分别记录。

| 场景 | 会话 | 实际结果 |
|---|---|---|
| 比赛原例 | `20261122-192541-domain89-2839` | 进入 2B 并走到终态。T2 完成且真值通过，其后同批派发 T1/T3。全场感知只解码了 2、3、10，T1 无可用地图定位而跳过；T3 任务判定完成，但真值停留窗口未通过（最大角速度 0.229 rad/s）；TC1 按依赖标为 `blocked`。 |
| 并行后 T2 | `20261122-193703-domain90-6808` | 2B 成功。T1 分给机器人 2、T3 分给机器人 1，同批启动；T1、T3、T2 分别在仿真时钟 297.55、358.88、396.73 s 通过任务判定和真值停留核验。没有派发 TC1。 |
| TC1 先行 | `20261122-194925-domain91-9660` | 两个 2B 任务均由协调器标记完成。TC1 于 286.85 s 返回成功，T2 于 286.91 s 派发并通过真值核验。TC1 的独立真值核验未通过：机器人 2 的真值朝向误差 16.5°，超过 14.3°；估计误差为 10.1°。T1 未定位，但 2B 未请求 T1 或 T3。 |

当前协调器在同批单目标任务全部返回后调度下一批。因此第二例中的 T2 等到 T3 也结束，虽然它仅依赖 T1。三轮中，只有第二轮的全部 2B 目标均通过 Gazebo 真值。任务依赖使用救援 Action 返回的估计判定；独立真值核验用于仿真评估，因此第三轮中 TC1 的真值失败不会挡住 T2。

仿真沿用 Task 2A 结束时的位置。规则书 V0 的阶段说明与 §6.6 对重新摆位的描述有差异；上述实验未实现标准起点复位，不作为正式赛制验收。原始 API 响应、运行日志和真值结果留在本地 `runtime/task2b-experiments-20261122/` 与 `tests/results/runs/`。仓库只保留复现实验的计划、用例和结论。
