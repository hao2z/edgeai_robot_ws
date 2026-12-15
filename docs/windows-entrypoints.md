# Windows入口与测试职责

所有命令从仓库根目录运行。

语言在启动脚本顶部的 `$Language` 参数设置，默认 `zh`（中文）。也可直接传参：

```powershell
.\Start-Autonomous-Mission.ps1 -Language en
# 各阶段参与机器人名单在所选地图的 robots*.yaml 中配置。
# 中文：-Language zh；导航测试、协作测试、纯仿真入口也支持同一参数。
```

影响项目终端事件、任务阶段、真值核验摘要与 RViz 自定义诊断面板。ROS/Gazebo/RViz 自带界面及原始日志保留原文；不改变导航与任务规则。语言在启动时确定，已有会话需下次启动时切换。

| 入口 | 职责 |
|---|---|
| `Start-Robots.ps1` | 通过 SSH 准备实体机器人环境、部署源码、启动硬件与闭环驱动并检查数据；默认四车 |
| `Start-Robot-Services.ps1` | 启停真机通信桥、硬件话题/TF适配器及机器人管理节点；默认使用 `real_test.yaml`，共用任务资源生成，完整真机任务尚未验收 |
| `Deploy-Robots.ps1` | 单独部署实体机器人项目环境并等待构建 ready；完整启动流程见[真机部署说明](distributed-deployment.md) |
| `Start-Autonomous-Mission.ps1` | 本地仿真与独立 R1 协调器；默认部署检查，`-NoDeploy` 复用已部署版本 |
| `Start-Simulation.ps1` | 只启动场景，可选机器人数量、场地、SLAM |
| `Start-Navigation-Test.ps1` | 人工选点、真值地图运动测试快捷入口 |
| `Start-Cooperative-Test.ps1` | 协作救援专项测试 |
| `Stop-Simulation.ps1` | 统一停止任务与仿真，默认关闭项目工作终端；加`-KeepTerminals`保留终端 |
| `Open-ROS-Terminal.ps1` / `Open-ROS-Monitor.ps1` | 分别打开命令终端、实时日志监视 |
| `Start-Mission-Monitor.ps1` | 通用任务监控：独立监控桥、RViz、实时日志和 Task2B 窗口；`-SessionDirectory` 指定本地会话目录，关闭监控不停止任务 |
| `Diagnose-Controller.ps1` / `Repair-WSLg.ps1` | 控制器诊断、显示环境修复 |
| `R1-Simulation.ps1` | 同步及构建 R1 专用仿真环境、远端任务启停、本地 RViz/ROS 指令与日志、按需 Gazebo 界面 |
| `Start-Remote-Simulation.ps1` / `Stop-Remote-Simulation.ps1` | 远端仿真快捷启停；默认打开本地 RViz 与浏览器 Gazebo，停止时清理监控和远端进程并下载结果 |

```powershell
.\Start-Simulation.ps1 -Robots 2 -SLAM
.\Start-Navigation-Test.ps1
.\Stop-Simulation.ps1
.\Stop-Simulation.ps1 -KeepTerminals
```

远端仿真使用独立的 `edgeai-simulation-benchmark` 容器，复用已经部署的 GPU 环境。
源码仍只在当前仓库修改；同步包含未提交源码，排除 runtime、凭据、构建目录及 VS Code 设置。
不会启停原 R1 协调器或推理服务。SSH 用于部署与进程管理，ROS 数据直接经认证
Zenoh 桥接（R1 TCP 18988），日志直接经认证 HTTP（18989），不套 SSH 数据隧道。
远端应用域为 198，协调器域为 196，本地监控域为 194，不接入真机任务域。
隔离仿真使用回环发现，域间保留端口间隔以容纳四车的 DDS 参与者。

```powershell
# 推荐快捷入口：参数默认值可在脚本顶部调整；不启动推理服务。
.\Start-Remote-Simulation.ps1
.\Stop-Remote-Simulation.ps1
# 仅观察 RViz、不打开远程桌面：-Gui:$false；两种界面均关闭：再加 -Rviz:$false。
# 首次使用或修改后：同步、增量构建、启动；首次运行时凭据只需保存一次。
.\R1-Simulation.ps1 Start -Arena obstacle_rooms -Monitor
# 源码未变化时跳过部署；图像和代价图默认不转发，可在启动时按需开放。
.\R1-Simulation.ps1 Start -NoDeploy -Images -Costmaps
.\R1-Simulation.ps1 Status
.\R1-Simulation.ps1 Monitor
.\R1-Simulation.ps1 Logs
.\R1-Simulation.ps1 Gui
.\R1-Simulation.ps1 Stop
.\R1-Simulation.ps1 Fetch  # 单独下载最近一轮完整结果；Stop 也会自动下载
```

启动入口在远端任务和本地监控启动确认后返回终端；RViz、活动/指令窗口及日志同步由独立监控进程管理。
关闭启动终端不影响它们，`Stop-Remote-Simulation.ps1` 统一清理。需要前台观察监控输出时加 `-Wait`。
后台监控自身的输出在 `runtime/remote-simulation/<session>/monitor-worker*.log`。

SSH 使用本机密钥。首次运行管理操作时，入口从 Windows 凭据提示读取 R1 sudo 密码，
并用当前 Windows 用户的 DPAPI 加密保存至 `%LOCALAPPDATA%\EdgeAI\r1-sudo.credential.xml`；
之后启动、状态查询及停止会自动读取并通过 SSH 标准输入交给 sudo，不再交互询问。
该凭据文件不在仓库内。更换密码时删除该文件后运行一次管理命令重新录入。
机器人账户自身的硬件启动/清理入口不使用 sudo；这里的 sudo 仅用于 R1 仿真容器管理。
同步后自动判断构建需求：已有 YAML/行为树/脚本/提示词的修改不构建；C++、包元数据、
接口或安装文件增删才增量构建。构建失败会保留待构建标记，下次不能误跳过。
手动强制构建用 `R1-Simulation.ps1 Build`，仅同步用 `Sync`。
源码同步仅重写内容或权限有变化的文件。启动和停止会显示远端管理步骤及耗时。
`Stop-Remote-Simulation.ps1` 默认只关闭监控和远端仿真，完整日志保留在 R1；
需要同时打包下载全部结果时加 `-FetchResults`，或稍后运行 `R1-Simulation.ps1 Fetch`。
实时监控已经同步到本地的日志仍会保留，不必每次停止都下载完整结果。

默认还打开 **ROS Live Monitor** 关键事件窗口，复用 HTTP 同步到本地的 `events.log`，
不额外订阅图像或完整 `/rosout`。`-ActivityMonitor:$false` 可关闭这个窗口。
关闭监控连接/停止仿真时，该窗口也随其生命周期标记退出。
需要重新打开活动窗口，可运行 `R1-Simulation.ps1 Logs`；同一会话的多个视图共享单个日志同步写入者。

`Start-Remote-Simulation.ps1` 默认 `-Task2BInteractive:$true`，监控连接后提前打开指令窗口。
窗口通过远端 `/commands` 的 `console_status` 等待任务阶段就绪，期间不发送推理或派发请求；
只有协调器允许 Task 2B 时才显示输入提示。推理服务仍由 `R1-Inference.ps1` 单独启动。
不需要 Task 2B 的测试可传 `-Task2BInteractive:$false`。该选项在会话启动时确定，
不能靠打开窗口追溯启用已经以 false 启动的旧会话。
指令服务复用本轮HTTP端口18989及独立监控凭据，服务在独立R1协调器容器中执行校验和派发，
与原协调器18989端口独立。

日志位置：本机直接仿真在 `tests/results/runs/<session>/`，由 `runtime/latest-session.txt` 指向；
R1原始日志在 `/home/ypfree/edgeai-simulation-benchmark/results/<session>/`，
对应容器内 `/opt/edgeai/results/<session>/`；其本机镜像在
`runtime/remote-simulation/<session>/logs/`，监控自身的 `local-bridge.log` 位于该会话目录下一层。
`events.log` 是活动窗口摘要，`console.log` 与各节点日志用于详细排查，
`task2b-round-N/inference.jsonl` 保存指令与推理记录。

`Sync` 只同步，`Build` 只构建，`Deploy` 同步并构建，`Probe` 检查实际跨网收到的
clock、map、TF 和各车 robot_description。RViz 保留原导航面板与手动选点工具，
用收到的 `/clock` 显示近10秒平均倍率，不需要传回传感器数据来估算倍率。
关闭它只断开本地监控，远端任务继续运行。日志连续同步到
`runtime/remote-simulation/<session>/logs/`，原始结果留在
`/home/ypfree/edgeai-simulation-benchmark/results/<session>/`。
`Gui` 直接访问 R1 的 HTTP/WebSocket 19000 端口，使用凭据验证桌面连接；
不使用 SSH 数据隧道，仅附着现有 Gazebo 服务端，不另起物理仿真。
GUI 使用软件渲染，不改传感器的 EGL/GPU 渲染。
本机无需另装 VNC 客户端，使用已有浏览器；新增 noVNC/Xvfb 等只装在 R1 专用容器。
倍率插件首次更新需在本地 WSL 执行 `bash scripts/setup/build-workspace.sh --packages-select edgeai_navigation_rviz`。
公网地址变化时使用 `-R1Address`；SSH 管理仍使用本机 `r1` 别名。

专用仿真桥双向开放 Topic、Service、Action，不逐项维护白名单；原真机与协调器桥的
策略保持独立。接口发现本身有开销，普通数据按匹配的订阅传送。图像和代价图在
RViz 中默认关闭，需要时可手动打开，或启动时传 `-Images -Costmaps`。
本机可像本地运行一样发送 ROS 指令；监控连接期间，在仓库 WSL 终端运行：

```bash
bash scripts/remote/simulation-command.sh ros2 service call /mission/control/status std_srvs/srv/Trigger '{}'
bash scripts/remote/simulation-command.sh ros2 service call /mission/start_stage/rescue std_srvs/srv/Trigger '{}'
bash scripts/remote/simulation-command.sh ros2 service call /robot2/navigation_authority/set_manual std_srvs/srv/SetBool '{data: true}'
```

RViz 面板按钮默认控制 robot1，其他车辆可使用带命名空间的 ROS 接口。
手动导航先取得控制权，等待旧任务取消，再用 2D Goal Pose；其 Topic 可在 RViz Tools
中改为 `/robot2/goal_pose` 等。任务阶段和生命周期管理仍由远端现有节点执行。

`midterm`场地最多两台机器人；四台机器人开发测试使用`-Arena simple`。

常规算法、配置和 ROS Action 回归保留在 `tests/exploration/`。人工仿真检查在 `tests/simulation/`，执行前需停止已有仿真。`verify-simulation-extension.sh` 使用开发场地和四机器人配置检查传感器及可选运动。

已删除无独立检查能力的`tests/simulation/launch-test.sh`，使用上述纯仿真入口替代。已删除路径失效的`run-authority-tests.sh`包装，策略与ROS回归仍分别运行：

```bash
bash scripts/ros/ros-command.sh python3 tests/exploration/test_navigation_authority.py
bash scripts/ros/ros-command.sh python3 tests/exploration/test_authority_ros.py
```

旧MPPI专项工具集中到`tests/manual/mppi/`；当前默认控制器不是MPPI，无需在日常回归中执行这些工具。
# 真机集成任务入口

启动和停止与远端仿真采用相同的操作习惯：启动检查并部署机器人与 R1，源码摘要一致且构建就绪时跳过部署/构建；每轮生成独立 `physical-时间戳` 会话，保留历史结果。重新测试先停止上一轮，停止不删除源码、环境、构建缓存、日志或推理服务。

```powershell
.\Start-Physical-Mission.ps1
.\Stop-Physical-Mission.ps1
# 已确认当前版本完成部署时，跳过部署检查：
.\Start-Physical-Mission.ps1 -NoDeploy
# 仅部署，不启动任务：
.\Deploy-Physical-Mission.ps1
```

统一停止依次请求停止 R1 任务、各车管理服务，最后关闭本机监控，默认保留硬件驱动（`KeepHardware = $true`）以加快重复测试；需要同时停止驱动时传入 `-KeepHardware:$false`。某一端失败仍尝试停止其他端，并最终明确报告未确认项。R1 路由与推理独立保留。R1 首次环境建立仍使用 `R1-Coordinator.ps1 Provision`，日常部署不安装系统依赖；所需 R1 凭据复用已有 Windows 加密凭据缓存。

硬件接口已按四车探测记录配置 `realsense_camera_color_optical_frame → camera_optical_frame`，同一映射应用于图像/CameraInfo 头与 TF。对齐深度使用彩色相机光学坐标系，原始深度光学帧保留独立名称。

真机和远端仿真复用同一个本机监控程序。集成入口默认打开 RViz、实时日志窗口和 Task 2B 指令窗口；真机 RViz 使用 `use_sim_time=false`、固定 `map` 坐标系，移除仿真真值显示。关闭监控不停止任务。可独立重新连接或关闭本机监控：

```powershell
.\Start-Physical-Monitor.ps1
.\Start-Physical-Monitor.ps1 -Stop
```

各车 agent 通过已有 ROS 桥提供增量日志，R1 按会话保存到 `robots/<robot>/profiles|services|hardware/`，本机通过 HTTP 同步到 `runtime/sessions/physical/<session>/logs/`。关键错误以机器人 ID 摘要到 `events.log`，完整原文保留；`robot-log-status.json` 对每台配置车辆报告日志是否可用及接收年龄，缺失不会静默省略。断线保留游标并续传，文件轮转重新读取，不传输密钥或任意文件。本流程不提供真机世界真值，也不默认录制全部图像、雷达或 rosbag。

本机监控与日志不参与控制闭环；机器人 agent 和 R1 均需部署包含日志接口的版本。旧服务不会凭本机更新自动获得该能力。初始化时日志可晚于任务服务出现，监控断线不取消任务。

`Start-Physical-Mission.ps1` 默认读取 `config/arenas/real_test.yaml`，按其中明确列出的车辆启动硬件驱动、通信桥和管理服务，再启动 R1 集成任务。复用仿真的任务树与阶段接口，使用真实时间，不启动 Gazebo、仿真传感器或仿真里程计。运行前先按现场摆放修改初始位姿，并用部署入口同步当前源码到机器人及 R1。

```powershell
.\Start-Physical-Mission.ps1
# 硬件驱动已启动时：
.\Start-Physical-Mission.ps1 -StartHardware:$false
```

默认打开 Task 2B 指令窗口；推理服务仍单独启用。`Start-Robots.ps1` 和 `Start-Robot-Services.ps1` 继续保留供分步启动和诊断。公共阶段管理、目标记录和会话资源直接运行在 R1；各车服务只负责本车 agent、驱动适配和通信桥。启动入口先向 R1 提交资源，再启动任务，不再向某台机器人请求初始化配置。

启动按步骤执行并逐步输出 `==> [步骤] started/done/FAILED`（deploy、r1-bridge、hardware、robot-services、r1-coordinator、monitor）；`runtime/latest-physical-session.json` 在第一步前写入，记录当前步骤、已完成步骤和失败原因，因此中途失败后仍可直接运行 `Stop-Physical-Mission.ps1` 清理。管理服务以 `-Replace` 启动：若车上残留本团队上一会话的服务，只停止其状态文件记录的进程后重启，不触碰其他进程。服务启动后、R1 任务开始前，在每车应用域、以 agent 相同环境检查 `/<robot>/scan`、`/<robot>/odom`、`/<robot>/camera/image` 有数据，且 `odom→base_footprint`、`base_footprint→lidar_link`、`base_footprint→camera_optical_frame` 可查询；任一缺失即停止并列出缺项，服务保留供诊断。机器人构建后的自检额外确认各 profile 使用的 ROS 包（含 frontier）可解析、带 shebang 的已安装脚本具有可执行位。硬件启动前先以组织方启动器相同的 Pixi、`robot.env` 与工作空间串行执行一次 `pixi run --frozen true`，避免重启后各模块并发解析时互相锁死；驱动就绪等待上限为 150 s。启动的第一步是本机预检（约 20 s，`scripts/deployment/preflight.py`，`-SkipPreflight` 可跳过）：Python 语法与未定义名、Shell 脚本必须为 LF、YAML 可解析、按当前场景生成一次任务资源并校验救援配置、快速硬件/部署单测；任一失败即停止，R1 和机器人均未改动。部署时 R1 协调器与各机器人并行部署；机器人源码变化只在硬件相关源码（`src/edgeai_hardware/`、`scripts/ros/ros-command.sh`、Pixi 清单与锁文件）变化时才停止并重启硬件，仅改地图、导航或任务配置时硬件保持运行。

状态查询和分步停止：先停止 R1 任务，再停止各车管理服务和硬件驱动。

```powershell
.\R1-Coordinator.ps1 Stage -Session physical-fleet -Stage status
.\R1-Coordinator.ps1 Stop -Session physical-fleet
.\Start-Robot-Services.ps1 -Action Stop
.\Start-Robots.ps1 -Action Stop
```
