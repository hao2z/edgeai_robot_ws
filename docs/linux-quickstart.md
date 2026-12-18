# Linux 上手

这份指南面向在 Ubuntu 上开发和测试的队员。所有功能都通过仓库根目录下的 `edgeai.sh` 进入，不需要 PowerShell，仓库也可以放在任意路径。WSL 使用同一套命令，Windows 上的 `.ps1` 入口本质上也是在 WSL 里调用这些脚本，见 [Windows 入口](windows-entrypoints.md)。

推荐环境是 Ubuntu 24.04 + ROS 2 Jazzy，并带图形桌面（Gazebo 和 RViz 需要显示）。

## 第一次运行

```bash
git clone --branch codex/Junnan-dev https://github.com/hao2z/edgeai_robot_ws.git
cd edgeai_robot_ws

# 安装 ROS 和系统依赖（只需一次，安装器要求 Ubuntu 24.04）
sudo bash scripts/setup/install-native-ros.sh
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y

# 以普通用户构建
bash edgeai.sh build
bash edgeai.sh navigation --check
```

请在干净的 shell 中运行，不要先激活 Conda 或 Pixi 环境。构建产物放在 `~/.cache/edgeai-native-build`，源码目录保持干净。机器上已经装好 ROS 的话，可以跳过安装那几步。

`navigation --check` 只检查本机依赖，不启动任何东西。它通过后，就可以先试一次手动导航：

```bash
bash edgeai.sh navigation
```

Gazebo 和 RViz 打开后，在 RViz 的导航面板或选点工具里点一个目标，机器人会开过去。这个模式加载的是仿真真值地图和定位，适合调导航参数；它不跑自主探索，不能当作完整任务的验收。

## 哪些功能需要 R1

R1 是比赛提供的边缘节点。车队协调、日志服务和语言模型都跑在它上面，所以完整任务需要能连上 R1，单机开发不需要。

| 命令 | 只需本机 | 需要 R1 |
|---|---|---|
| `build`、`test`、`shell`、`stop`、`monitor`、`diagnose` | ✓ | |
| `navigation`、`simulation`、`cooperative` | ✓ | |
| `check`、`mission` | | ✓ |

要使用 `check` 和 `mission`，需要先准备好三样东西：

1. `~/.ssh/config` 中有一个名为 `r1` 的主机别名，能用密钥免密登录（`ssh r1 true` 不弹提示即可）。
2. 仓库里有 `runtime/r1-bridge.key`。这是桥接凭据，不进 Git，找队友要一份，或者在 Windows 上运行 `R1-Bridge.ps1 Deploy` 生成。
3. R1 上已经部署好协调器（`R1-Coordinator.ps1 Provision`，每台 R1 只需一次），并且当前没有别人的会话在运行。

准备好后运行 `bash edgeai.sh check`，确认本机和 R1 都就绪；它同样不会启动或停止任何东西。

### R1 的地址

R1 的地址和端口只写在 [`config/deployment.yaml`](../config/deployment.yaml) 的 `r1:` 段里。Python、Shell、PowerShell 入口和 R1 上的服务都从这里读取，换一台 R1 时只改这一处：

```yaml
r1:
  host: 130.237.11.123
  bridge_port: 18988     # Zenoh 路由，机器人和监控都连这里
  service_port: 18989    # HTTP：日志、指令和 Task 2B 控制台
  inference_port: 18080  # llama.cpp
  desktop_port: 19000    # 远端仿真的 Gazebo 网页桌面
```

临时连另一台主机时，不必改文件，设置 `EDGEAI_R1_HOST=<地址>` 即可。登录账户由 SSH 别名 `r1` 决定，R1 上的文件都放在该账户的家目录（`~/edgeai-coordinator` 等）。换主机或账户后，重新运行一次 `R1-Coordinator.ps1 Deploy` 和 `R1-Bridge.ps1 Deploy`。

## 日常命令

```bash
bash edgeai.sh mission                  # 完整任务：探索建图 → 搜寻目标 → 救援
bash edgeai.sh mission --arena competition
bash edgeai.sh mission --single-robot   # 单机对照
bash edgeai.sh mission --joint-mapping  # 多机联合建图（默认单机建图）
bash edgeai.sh navigation               # 手动选点导航
bash edgeai.sh stop                     # 停止本项目启动的任务和仿真
bash edgeai.sh --help                   # 全部命令和参数
```

`mission` 默认使用 `obstacle_rooms` 场地、RPP 控制器和 Smac Lattice 规划器。常用参数：

```bash
bash edgeai.sh mission --controller rpp --planner lattice --domain 86 --duration 600
bash edgeai.sh mission --depth-obstacles true
bash edgeai.sh mission --language en    # 事件和 RViz 面板用英文，默认中文
```

`--duration` 只限制探索阶段，补搜和救援各有独立预算，所以它不是整个任务的总时长。

启动新任务时，会先清理本项目上一轮登记的会话；需要保留的截图或日志请提前存好。按 Ctrl+C 结束当前任务。

其他几个命令：

- `bash edgeai.sh monitor`：在另一个终端跟踪最新会话的关键事件。Ctrl+C 只关闭这个查看器，不影响任务。
- `bash edgeai.sh shell`：进入已加载工作区的 ROS 终端，可以直接用 `ros2` 命令调试。
- `bash edgeai.sh diagnose --duration 20 --hz 10`：只读采样控制器和速度链，生成诊断摘要。
- `bash edgeai.sh cooperative`：跳过探索，直接在静态地图上测协作救援。它复用上一轮生成的导航配置，因此刚克隆的仓库要先跑一次 `mission` 或 `navigation`，或者用 `--params` 指定一份配置。
- `bash edgeai.sh simulation robot_count:=2 …`：只启动仿真器，参数按 `ros2 launch` 的 `name:=value` 格式传入。它不做会话管理，Ctrl+C 即停。

## 监控窗口

`mission` 启动后会另外打开三个窗口：RViz、活动日志和 Task 2B 指令输入。它们只用来观察，关掉不会影响任务。

在 WSL 里，这些窗口默认作为 Windows 窗口打开，体验和 `.ps1` 入口一致。在原生 Linux 上，RViz 直接启动，日志和指令窗口会自动寻找一个终端程序（gnome-terminal、konsole、xfce4-terminal 或 xterm）。如果你用别的终端，可以这样指定：

```bash
export EDGEAI_TERMINAL='kitty --title {title}'   # {title} 会替换成窗口标题
```

找不到终端时任务照常运行，日志里会打印出本该在窗口中执行的命令，你可以手动运行它。想在 WSL 中也改用 Linux 窗口（借助 WSLg），设置 `EDGEAI_MONITOR_DESKTOP=linux`；WSL 默认不带终端程序，需要先 `sudo apt install xterm`。

## 修改参数和查看结果

导航参数在 `src/edgeai_navigation/config/`。每次运行时实际生效的配置会写到会话目录下的 `nav2-runtime.yaml`，参数和预期不符时先查这个文件。

每次运行都会生成一个会话目录，位于 `tests/results/runs/`，最新一次的路径记录在 `runtime/latest-session.txt`。会话目录里主要有这些文件：

| 文件 | 内容 |
|---|---|
| `events.log` | 关键事件，和活动窗口显示的一致 |
| `mission-result.json` | 整体结果 |
| `target-search-result.json` | 目标搜寻结果 |
| `rescue-result.json`、`cooperative-result.json` | 单车救援、协作救援结果 |
| `mission-runtime.json` | 本轮实际使用的目标清单等运行参数 |
| `task-unit-events.jsonl`、`mission-trees/` | 任务单元事件和行为树快照，排查流程问题时用 |

这些都是生成文件，不提交到 Git。

任务流程由行为树描述：总树在 `src/edgeai_mission/config/integrated.xml`，搜寻子树在 `config/tasks/find_targets.xml`。如果启动时提示任务程序过期，重新构建这个包：

```bash
bash scripts/setup/build-workspace.sh --packages-select edgeai_mission
```

## 显示和平台差异

原生 Linux 会沿用你已有的 `DISPLAY`、`WAYLAND_DISPLAY` 和 GPU 设置，WSL 会自动套用 WSLg 的默认值。如果自动检测有误，可以用 `EDGEAI_DISPLAY_PLATFORM=native` 或 `wslg` 强制指定。

Windows 入口会自动截图、最大化窗口并在结束时关闭终端，Linux 上没有这些操作，截图需要自己完成。另外，原生 Ubuntu 桌面目前只做过入口和环境检查，还没有完整跑过一次带图形界面的任务。遇到问题请记录下来。

## 延伸阅读

- [任务流程](task-workflow.md)：各阶段的执行顺序和接口
- [目标地图绑定](target-map-anchoring.md)：地图优化后目标坐标如何更新
- [车队协调](fleet-task-coordination.md)：任务分配、联合建图和失败处理
- [测试指南](../tests/README.md)：`bash edgeai.sh test` 和 ROS 回归测试
