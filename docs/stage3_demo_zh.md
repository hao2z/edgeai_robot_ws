# Stage 3 队内演示指南

建议直接用已配置好的电脑共享屏幕。一次演示约 2–3 分钟，包含介绍、启动仿真和看验收结果。四车仿真默认开 Gazebo 和 RViz，请求 2 倍仿真速度。

这次演示回放 **Edge Node 的 NVIDIA L4 上实际生成的模型输出**。仿真从同一张 Stage 1 冻结地图和 Stage 2 四车停车状态开始，现场运行导航、停车、任务更新和救援验收。模型推理已提前完成，当前版本的实时 Edge 接入仍待联调。

## 1. 一条命令启动

在工作区终端运行。同一台电脑上的其他项目仿真先正常退出。终端使用桌面会话，以便显示两个窗口。

```bash
cd /home/yishu/Projects/RobChallenge/edgeai_robot_ws
demo_out="artifacts/stage3_team_demo_$(date +%Y%m%d_%H%M%S)"
./scripts/run_stage2.sh \
  --handover artifacts/stage1_priority_20261212_c/part1 \
  --stage2-run artifacts/stage2_speed_20261212_a \
  --stage3-fixture artifacts/stage3_edge_replay_20261212_a/fixture.json \
  --output "$demo_out"
```

这条命令直接使用已冻结的输入。每次启动会生成新的结果目录。希望队友更容易看清改目标时的短暂停车，可以在启动参数末尾加 `--speed 1`。

## 2. 屏幕上看什么

1. **启动。** Gazebo 先打开。终端打印 `Four localization streams ready` 后看 RViz，`Stage 2 fleet` 图层会显示四台带编号的车。图层名称沿用四车显示配置。讲解时让队友盯着绿色的 **3 号车**，另外三台在本例中待命。
2. **出发。** 开始后，3 号车接到 *“Send robot_3 to a new normal rescue at (0.35, 0.0) in the global map.”*，向地图上的绝对坐标任务出发。
3. **途中改目标。** 约第 **4 个仿真秒**收到 *“Move that rescue to 3.25 metres west and 0.20 metres south of marker_1. Keep robot_3 assigned.”*。模型输出 `offset_m: [-3.25, -0.2]`。系统取消旧导航，确认停车后根据冻结地图中的 `marker_1` 位置换算新目标，还是由 3 号车执行。
4. **计分。** 3 号车到新目标区域后静止至少 10 个仿真秒。系统只给最终版本 `s3-a-v2` 计分。结束时两个窗口会自动关闭，终端打印验收结果。此前同一份输入的实测约 **33 秒墙钟时间**，其中任务耗时 **36.843 仿真秒**。

## 3. 给队友看验收结果

仿真退出后，在原终端运行下面两条。第一条看验收，第二条看最终计分的任务版本和时间。

```bash
cat "$demo_out/result.json"
cat "$demo_out/stage3/rescue_results.csv"
```

| 要说明的事 | 看哪里 |
|---|---|
| 动态改任务确实执行了 | `stage3/task_updates.json` 中依次出现 v1 分配、v1 取消、v2 分配和 v2 完成。 |
| 旧任务停车后才切换 | `result.json` 的 `stopped_before_reassignment` 为 `true`。 |
| 最终救援有效 | `expected_tasks`、`joint_holds` 和 `safe_mode` 为 `true`，碰撞样本均为 0。参考轮 9 项全过，独立观测驻留 10.313 仿真秒。 |
| 输出来自哪次模型推理 | 根目录 `fixture.json` 的 `events[].edge_inference` 有原始输出、模型名称和推理耗时，分别为 0.815 秒和 0.897 秒。 |

可以用一句话介绍：**“两条英文指令已由 Edge 上的模型解析。这次现场跑的是四车执行，3 号车途中停车换目标，最后完成救援。”** 本地验收文件的 `llm_inference: false` 对应本次仿真进程。现场演示不需要登录 Edge，也不占用共享 L4。

## 4. 队友换机器复现

队友需要当前 `zyq` 工作区的 Stage 2 / Stage 3 代码。演示代码目前包含本地未提交改动，仅拉取 GitHub 上的分支不能保证拿到这个版本。建议这次先共享屏幕。需要对方自己跑时，同步代码和下列输入，保留目录结构。

- `artifacts/stage1_priority_20261212_c/part1/` 整个冻结包。程序会校验哈希。
- `artifacts/stage2_speed_20261212_a/run.json` 和同目录下 `stage2/` 中的 `robots.csv`、`stage2_rescue.json`、`task_allocation.csv`。
- `artifacts/stage3_edge_replay_20261212_a/fixture.json`。这些 `artifacts/` 文件被 Git 忽略，需要另行复制。

在新机器的仓库目录按 [仓库安装说明](../README.md) 准备 Pixi 和 ROS 2 仿真环境。首次使用或切换到这份代码后执行 `pixi run colcon build --symlink-install`。再用第 1 节命令，把第一行 `cd` 换成实际仓库路径。

## 5. 常见问题

- **提示另一个演示在运行。** 先在旧仿真的启动终端按 Ctrl+C，并等它清理退出，再重新运行。
- **提示交接包摘要不匹配。** Stage 1 和 Stage 2 必须来自对应的两次验收，按第 1 节用原始配套输入。
- **窗口打开但机器人暂时没动。** 先等四套定位就绪。若程序最终失败，先看新目录的 `result.json`。启动异常可看 `exception.log` 和 `stage3/simulation.log`，任务问题看 `stage3/task_updates.json` 和 `stage3/rescue.log`。保留这一轮结果，用新目录重试。
- **想补演两车协作。** 参考 [Stage 2 四车救援](stage2_zh.md)。它独立展示普通目标单车救援和协作目标两车共同驻留，参考轮 182.766 仿真秒。建议先演 Stage 3，再按需要补演这一轮。
