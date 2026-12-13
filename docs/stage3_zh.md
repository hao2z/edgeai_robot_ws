# Stage 3 本地任务更新

使用已冻结的 Stage 1 地图、目标与 Stage 2 四车停车位、分配及救援记录。仿真重新生成四台车，以导出的 AMCL 位姿在练习场恢复。Stage 2 的已完成救援只读。新任务使用独立的 `s3-` 编号。测试时只用结构化样例替代模型输出，未运行任何 LLM，不属于正式 Edge 验收。

## 复现

在工作区运行下面的命令。输入来自本机，不随 Git 分发。没有对应产物时，先按 [Stage 2](stage2_zh.md) 运行并替换两处输入路径。使用默认 GUI、请求 2 倍、独占本地仿真锁和同一套四车启动脚本，每次自动创建新目录。

```bash
./scripts/run_stage2.sh \
  --handover artifacts/stage1_priority_20261212_c/part1 \
  --stage2-run artifacts/stage2_speed_20261212_a \
  --stage3-fixture src/edgeai_autonomy/config/stage3_fixture.json
```

启动前校验 Stage 1 文件哈希与 Stage 2 记录的交接包摘要，检查停车状态及每台车的起点和车体是否重叠。沿用 Stage 2 保护和本机 ROS 话题，包括提前终止信号 `/stage2/end`。仿真真值仅供独立验收。样例的 `expected` 仅由评估进程读取，不传给控制器。

## 指令与审计

- `stage3.py` 通过 `interpret(english_text, mission_snapshot)` 接收解析结果。测试事件使用独立 ID、原始英文、阶段相对秒和明确标注的 `test_output`。输出支持 create、update、reassign，位置为 map_xy、target 或 relative_to 加 offset_m。相对偏移按公共地图 x、y 轴计算。count 为人数，robots 指定必须入选的机器人，after 限制前置任务。
- 同一时间执行一个任务，支持单车或双车。指定车辆、引用、人数、顺序或停车路线不成立时拒绝更新并保留原方案。重复事件不会重复执行。有效改派会关闭旧动作，等待 Nav2 结束和新里程计连续静止 0.4 秒，按停车后状态重新规划。若停车后已无解，安全结束并报告失败。旧版本的完成回执不会计分。
- 顶层 `result.json` 给出独立验收，`fixture.json` 保存测试源。`stage3/` 内依次查看 `instructions.json`、`llm_outputs.json`、`task_updates.json`、`rescue_results.csv`、`robots.csv`。通过 event_id 和 assignment 关联指令、版本与执行。测试输出明确标记 test_only 和 llm_inference。保留的 Stage 2 数据在 `stage3/stage2.yaml` 的 stage3_test.retained 下。Stage 3 分配以 task_updates 为准。

## 2026-12-12 实测

3 号车先接收绝对坐标任务，在运动期间改为相对 marker_1 的虚拟目标。首次运行 `artifacts/stage3_local_20261212_a` 用时 36.302 秒。原 8 项检查通过，但 4.125 秒的交接没有留下充分的独立停车证据。新增交接检查离线复核该轮为失败，保留原记录。新检查在分配前 0.32 秒内核对旧车组至少 0.15 秒连续静止，并验证取消、接收指令和新分配的时序。

最终运行 `artifacts/stage3_local_20261212_b` 在 4.013 秒接收修改，4.575 秒确认旧任务停车并分配 v2，36.726 秒完成。9 项独立检查通过，真值驻留 10.354 秒，静态和同伴碰撞样本均为 0。仅 v2 计分。GUI、NVIDIA、请求 2 倍，总推进 48.245 仿真秒，墙钟 33.179 秒。离线测试共 165 项通过，覆盖相对坐标、不可用车辆、增加人数、冲突、幂等和旧回执。

本次实测只验证运动中改目标，未实测不同车辆之间的动态改派或增援。当前尚未实现多任务并发、三车以上的新驻留条件、正式英文模型解析、指定 Edge 上的推理与通信、连续实机阶段切换及主办方最终导出格式。
