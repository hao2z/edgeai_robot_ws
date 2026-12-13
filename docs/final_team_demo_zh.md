# 决赛三阶段队内演示

在已配置好的电脑上共享屏幕，从 Stage 1 建图开始，接着演 Stage 2 四车救援，最后演 Stage 3 动态改任务。预留 **10 分钟左右**。三段都默认打开 Gazebo 和 RViz，请求 2 倍仿真速度。上一段退出后再启动下一段。

现场建议采用下列经过验收的配套交接文件，保证队友能看到三段效果。每一段都会现场运行机器人。Stage 2 和 Stage 3 从历史冻结结果恢复，Stage 3 使用 Edge Node 上真实模型的历史输出。讲解时说明这些输入的来源。文末也给出了用当场产物串起来的方式。

## 1. Stage 1 单车自动建图和找目标

```bash
cd /home/yishu/Projects/RobChallenge/edgeai_robot_ws
demo_prefix="artifacts/team_demo_$(date +%Y%m%d_%H%M%S)"
./scripts/run_task1.sh --output "${demo_prefix}_s1"
```

看 RViz 中未知区域逐步变成地图，以及机器人自主移动和观察标记。默认到 **360 仿真秒**停车，输出地图、目标和机器人状态。上一轮参考结果找到了两个标记，无碰撞，截止时成功冻结。该轮在练习场的自由空间采样覆盖率为 100%，但探索流程未全部完成，所以交接包状态为 `partial`。这个状态允许下游读取已停车的冻结包。

结束后打开 `${demo_prefix}_s1/part1/handover.json` 和同目录的 `targets.csv`，让队友看到地图文件、目标坐标、停车确认和哈希。

## 2. Stage 2 四车调度和协作救援

在同一个终端继续运行。

```bash
./scripts/run_stage2.sh \
  --handover artifacts/stage1_priority_20261212_c/part1 \
  --output "${demo_prefix}_s2"
```

四车显示后，重点看两次分工。参考轮先由 **1 号车**完成普通目标，再由 **2、4 号车**错峰出发，在同一个协作目标区域内共同静止至少 10 秒。**3 号车**待命。参考任务时间 **182.766 仿真秒**，8 项验收通过，零碰撞。结束后看 `${demo_prefix}_s2/result.json` 和 `stage2/rescue_results.csv`。后者在该次运行目录下。

## 3. Stage 3 英文指令驱动动态救援

```bash
./scripts/run_stage2.sh \
  --handover artifacts/stage1_priority_20261212_c/part1 \
  --stage2-run artifacts/stage2_speed_20261212_a \
  --stage3-fixture artifacts/stage3_edge_replay_20261212_a/fixture.json \
  --output "${demo_prefix}_s3"
```

看绿色 **3 号车**。它先向绝对坐标任务出发，约第 4 个仿真秒收到更新，停车后改去 `marker_1` 西 3.25 米、南 0.20 米处的新目标。参考轮用时 **36.843 仿真秒**，目标区静止 **10.313 秒**，9 项验收通过，零碰撞。

最后打开 `${demo_prefix}_s3/result.json` 看停车交接和驻留验收，以及 `stage3/task_updates.json` 看旧任务取消和新任务完成。原始英文和 L4 模型输出在该轮根目录的 `fixture.json`。这一步现场回放结构化输出，实时调用 Edge 的链路仍待联调。更多讲解和换机说明见 [Stage 3 队内演示指南](stage3_demo_zh.md)。

## 想用本场产物从头串到尾

- Stage 1 结束后，确认 `part1/handover.json` 已导出，有停车确认、两个标记和对应地图。Stage 2 命令里的 `--handover` 换成 `"${demo_prefix}_s1/part1"`。
- Stage 2 验收通过后，Stage 3 继续用同一个 `--handover`，并把 `--stage2-run` 换成 `"${demo_prefix}_s2"`。绝对坐标指令和基于标记的相对坐标指令都使用公共地图坐标系。
- 新一轮建图和停车位置可能变化，这条现场串接路径没有用本场新产物预验收。如果缺标记、交接不匹配或新目标不可达，保留该轮结果，回到上面对应阶段的参考输入，用新的输出目录继续演示。
