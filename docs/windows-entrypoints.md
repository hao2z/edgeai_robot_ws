# Windows 入口

在 Windows 上，项目通过仓库根目录下的一组 PowerShell 脚本操作。这些脚本负责打开窗口、保存凭据、通过 SSH 连接机器人和 R1；ROS 部分都在 WSL 中运行，和 [Linux 上手](linux-quickstart.md) 用的是同一批脚本。

所有命令都在仓库根目录执行。

## 第一次配置

在一台新电脑上按顺序完成下面几步。每一步都能单独验证，已经做过的可以跳过。

1. **安装 WSL。** 运行 `wsl --install -d Ubuntu-24.04`。入口脚本默认使用这个发行版名；如果你的发行版名称不同，每次传 `-Distro <名称>`。
2. **在 WSL 中构建。** 进入 WSL 里的仓库目录，按 [Linux 上手](linux-quickstart.md#第一次运行) 安装依赖并执行 `bash edgeai.sh build`。
3. **准备 Windows 侧的 Python（3.10+）。** 机器人相关入口第一次运行时，会把 `paramiko` 和 `PyYAML` 装到 `runtime/robot-tools`，不改动系统环境。如需指定解释器，用 `-Python` 参数或 `EDGEAI_HOST_PYTHON` 环境变量。
4. **配置 SSH 别名。** 在 `%USERPROFILE%\.ssh\config` 中为 R1 添加 `Host r1`，为每台机器人添加 `Host robot1` 到 `robot4`，都使用密钥登录。每个别名手动登录一次，信任主机密钥。机器人的 IP 和用户名同时写进 `config/robot_hosts.json`，R1 的地址和端口写在 `config/deployment.yaml` 的 `r1:` 段（详见 [R1 的地址](linux-quickstart.md#r1-的地址)）。
5. **初始化 R1（每台 R1 只需一次）。** 先运行 `.\R1-Coordinator.ps1 Provision`，再运行 `.\R1-Bridge.ps1 Deploy`。如果本地没有 `runtime/r1-bridge.key`，后者会从 R1 取回已有凭据，或新生成一份并上传。
6. **验证。** `.\Start-Autonomous-Mission.ps1 -CheckOnly` 通过，说明本机、WSL 和 R1 都已就绪。要用实体机器人的话，再运行 `.\Stop-Official-Drivers.ps1 -DryRun`，确认每台车都能连上（这个命令只查看，不做任何改动）。

机器人和 R1 的密码在第一次需要时输入，之后用 Windows DPAPI 加密保存在 `%LOCALAPPDATA%\EdgeAI\`，只有当前 Windows 用户能解密，也不会进入仓库。密码更换后，删除对应的凭据文件，下次运行时会重新询问。

## 选一种运行方式

| 场景 | 启动 | 停止 |
|---|---|---|
| 本地仿真，R1 负责协调 | `.\Start-Autonomous-Mission.ps1` | `.\Stop-Simulation.ps1` |
| 仿真也放在 R1 上跑，本地只看 | `.\Start-Remote-Simulation.ps1` | `.\Stop-Remote-Simulation.ps1` |
| 实体机器人 | `.\Start-Physical-Mission.ps1` | `.\Stop-Physical-Mission.ps1` |
| 手动选点导航（不需要 R1） | `.\Start-Navigation-Test.ps1` | `.\Stop-Simulation.ps1` |

三种完整任务都会打开同一套监控窗口：RViz、活动日志和 Task 2B 指令输入。窗口只用来观察，关掉不会影响任务，需要时可以用 `Start-Mission-Monitor.ps1` 或 `Start-Physical-Monitor.ps1` 重新打开。Task 2B 依赖的语言模型要用 [`R1-Inference.ps1`](r1-task2b.md) 单独启动。

多数入口支持 `-Language zh|en`，用来切换项目事件、阶段提示和自定义 RViz 面板的语言；ROS、Gazebo 自带的界面和原始日志不受影响。注意各入口的默认语言不完全相同（`Start-Autonomous-Mission.ps1` 默认英文，其余默认中文），语言在启动时确定，运行中的会话不能切换。

## 本地仿真

```powershell
.\Start-Autonomous-Mission.ps1                 # 默认 competition 场地
.\Start-Autonomous-Mission.ps1 -Arena simple   # 四台机器人的开发场地
.\Start-Autonomous-Mission.ps1 -NoDeploy       # R1 上已是当前版本时，跳过部署检查
.\Stop-Simulation.ps1                          # 停止任务和仿真，并关闭项目终端
.\Stop-Simulation.ps1 -KeepTerminals           # 保留终端窗口
```

Gazebo 和机器人在本机运行，车队协调在 R1 上运行。每个场地有几台机器人、各阶段由哪些车参与，都写在 `config/arenas/` 下对应场地的 `robots*.yaml` 中。`midterm` 场地最多两台机器人。

只想调试仿真或导航时，用下面这些更轻量的入口：

```powershell
.\Start-Simulation.ps1 -Robots 2 -SLAM   # 只启动场景
.\Start-Navigation-Test.ps1              # 真值地图上手动选点
.\Start-Cooperative-Test.ps1             # 静态地图上的协作救援专项
```

## 远端仿真

R1 有 GPU，仿真速度比笔记本快。远端仿真把 Gazebo 和整个任务都放在 R1 上的独立容器里运行，本机只负责显示 RViz 和日志：

```powershell
.\Start-Remote-Simulation.ps1
.\Stop-Remote-Simulation.ps1
```

启动时会把当前仓库的源码（包括未提交的修改）同步到 R1，只在必要时增量构建：改 YAML、行为树、脚本或提示词不触发构建，改 C++ 或包结构才会。入口确认远端任务和本地监控都已启动后就返回，此后关闭启动终端也不影响运行。

几个常用开关：

- `-Gui:$false`：不打开浏览器里的 Gazebo 画面，只看 RViz。
- `-Rviz:$false`：不打开 RViz。
- `-Images -Costmaps`：转发相机图像和代价图。默认不转发，以节省带宽。
- `-Task2BInteractive:$false`：不打开 Task 2B 指令窗口。该选项在启动时确定，之后不能再补开。
- `-Wait`：留在前台，查看监控进程的输出。

`Start-Remote-Simulation.ps1` 是 `R1-Simulation.ps1` 的快捷方式，需要更细的控制时直接用后者：

```powershell
.\R1-Simulation.ps1 Start -Arena obstacle_rooms -Monitor
.\R1-Simulation.ps1 Status     # 远端状态
.\R1-Simulation.ps1 Monitor    # 重新连接本地 RViz
.\R1-Simulation.ps1 Logs       # 重新打开活动日志窗口
.\R1-Simulation.ps1 Gui        # 在浏览器中打开 Gazebo
.\R1-Simulation.ps1 Probe      # 检查 clock、map、TF 是否真的传到了本机
.\R1-Simulation.ps1 Fetch      # 下载最近一轮的完整结果
.\R1-Simulation.ps1 Stop
```

远端仿真使用独立的容器和 ROS 域，不会影响 R1 上的真机协调器和推理服务。

### 向远端仿真发送 ROS 指令

监控连接期间，可以像在本地一样调用远端的 ROS 接口。在 WSL 中运行：

```bash
bash scripts/remote/simulation-command.sh ros2 service call /mission/control/status std_srvs/srv/Trigger '{}'
bash scripts/remote/simulation-command.sh ros2 service call /mission/start_stage/rescue std_srvs/srv/Trigger '{}'
bash scripts/remote/simulation-command.sh ros2 service call /robot2/navigation_authority/set_manual std_srvs/srv/SetBool '{data: true}'
```

RViz 面板的按钮默认控制 robot1。要手动控制其他车，先像第三条命令那样取得控制权，再在 RViz Tools 中把 2D Goal Pose 的话题改成 `/robot2/goal_pose` 等。

### 日志在哪里

- 本机镜像：`runtime/remote-simulation/<session>/logs/`，运行期间持续同步。
- R1 上的原始结果：`~/edgeai-simulation-benchmark/results/<session>/`。停止时默认不下载完整结果；需要时加 `-FetchResults`，或者之后运行 `R1-Simulation.ps1 Fetch`。
- 会话目录中最有用的几个文件：`events.log` 是活动窗口里看到的摘要；`console.log` 和各节点日志用于详细排查；`task2b-round-N/inference.jsonl` 是每轮指令和模型回复。

## 实体机器人

```powershell
.\Start-Physical-Mission.ps1
.\Stop-Physical-Mission.ps1
```

开始前，先在 `config/arenas/real_test.yaml` 中列出本次参与的车辆，并按现场摆放填写初始位姿。任务复用仿真中的行为树和阶段接口，只是改用真实时间，不启动 Gazebo 和任何仿真传感器。

启动会依次执行下面这些步骤，每一步都会输出 `==> [步骤] started/done/FAILED`：

1. **preflight**（约 20 秒）：在本机检查 Python 和 Shell 语法、YAML、任务资源和救援配置。这一步失败时，机器人和 R1 都还没有被改动。可用 `-SkipPreflight` 跳过。
2. **deploy**：把源码并行部署到 R1 和各台车。只有硬件相关源码变化时才会重启驱动，改地图、导航或任务配置不会动驱动。确认已是当前版本时，可用 `-NoDeploy` 跳过这一步。
3. **r1-bridge**、**hardware**：启动 R1 路由和各车的驱动。驱动已经在运行时，用 `-StartHardware:$false` 跳过。
4. **robot-services**：启动各车的管理服务，并检查每台车的 `scan`、`odom`、`camera/image` 有数据，关键 TF 可查询。缺任何一项都会停下并列出缺项，服务保留现场供排查。
5. **r1-coordinator**、**monitor**：在 R1 上启动任务，在本机打开监控窗口。

启动进度实时写入 `runtime/latest-physical-session.json`。因此即使中途失败，也可以直接运行 `Stop-Physical-Mission.ps1` 清理。停止时依次关闭 R1 任务、各车服务和本机监控。驱动默认保留，以便下一轮更快启动；需要一并关闭时传 `-KeepHardware:$false`。某一端停止失败时，其余部分照常停止，最后会列出未确认停止的部分。

只部署、不启动时，用 `.\Deploy-Physical-Mission.ps1`。

### 和组织方驱动冲突

如果 `Start-Robots.ps1` 或物理任务报告 `controller_conflict` 或 `partial_existing_stack`，说明车上运行着组织方的 `robot_start.sh`。用下面的命令关掉它们：

```powershell
.\Stop-Official-Drivers.ps1 -DryRun     # 先看看每台车上驱动归谁
.\Stop-Official-Drivers.ps1             # 让组织方的启动器按顺序退出
.\Stop-Official-Drivers.ps1 -Orphans    # 启动器已退出但还残留模块时使用
```

这个脚本只处理不是本项目启动的驱动。它通过 TERM 信号让启动器自己按顺序退出，不会强行杀进程。

### 分步操作

整合入口出问题时，可以逐步手动执行。`<session>` 是启动时打印的会话名，形如 `physical-20261218-104329-624`：

```powershell
.\R1-Coordinator.ps1 Stage -Session <session> -Stage status   # 查看当前阶段
.\R1-Coordinator.ps1 Stop -Session <session>
.\Start-Robot-Services.ps1 -Action Stop
.\Start-Robots.ps1 -Action Stop
```

`Start-Robots.ps1`（驱动）和 `Start-Robot-Services.ps1`（通信桥和管理服务）也可以单独启动，用于诊断。`Start-Robots.ps1` 默认只操作 robot4，多台车要用 `-Robots` 明确列出。更多细节见 [分布式部署](distributed-deployment.md)。

### 真机日志

各车的日志通过 ROS 桥增量传到 R1，再通过 HTTP 同步到本机的 `runtime/sessions/physical/<session>/logs/`。关键错误会带上机器人 ID 汇总进 `events.log`，完整原文另外保存。`robot-log-status.json` 列出每台车的日志是否可用、最近一次收到是多久之前，所以某台车没有日志时能直接看出来。

监控和日志都不参与控制。网络断开只会让日志暂时中断，恢复后从断点继续，任务不受影响。真机运行不记录世界真值，也不会默认录制图像、雷达或 rosbag。

## 其他工具

| 脚本 | 用途 |
|---|---|
| `Open-ROS-Terminal.ps1` | 打开已加载工作区的 ROS 终端 |
| `Open-ROS-Monitor.ps1` | 查看最新会话的实时事件 |
| `Diagnose-Controller.ps1` | 只读采样控制器和速度链 |
| `Repair-WSLg.ps1` | 修复 WSLg 显示问题 |
| `R1-Coordinator.ps1` | R1 协调器的部署、状态、阶段切换和比赛提交 |
| `R1-Bridge.ps1` | R1 上 Zenoh 路由的部署和启停 |
| `R1-Inference.ps1` | 语言模型服务，见 [Task 2B](r1-task2b.md) |

## 工作原理

这一节帮助理解上面各入口背后的设计，日常使用时可以跳过。

**网络。** 每台机器人有自己的 DDS 域，通过一个经过认证的 Zenoh 桥连接 R1 上的路由（`r1.bridge_port`）。日志和指令走认证 HTTP（`r1.service_port`）。两条通道都是直连，不经过 SSH 隧道，SSH 只用于部署和进程管理。远端仿真使用独立的域（应用 198、协调器 196、本地监控 194），不会接入真机任务的域。

**远端仿真的桥。** 仿真专用桥双向开放所有 Topic、Service 和 Action，不维护白名单，方便调试；真机和协调器的桥各自保持独立的策略。图像和代价图数据量大，RViz 中默认关闭。

**真机驱动。** 启动驱动前，先用与组织方启动器相同的 Pixi 环境串行执行一次 `pixi run --frozen true`。这样可以避免车辆重启后各模块并发解析环境而互相锁住。驱动就绪最多等待 150 秒。相机坐标系按四台车的探测结果统一映射：`realsense_camera_color_optical_frame` 在图像、CameraInfo 和 TF 中都改名为 `camera_optical_frame`。对齐深度使用彩色相机的坐标系。

**sudo。** R1 上的容器管理需要 sudo。密码第一次输入后加密保存在 `%LOCALAPPDATA%\EdgeAI\r1-sudo.credential.xml`，之后通过 SSH 标准输入交给 sudo，不会出现在命令行里。机器人上的操作都不需要 sudo。

**Gazebo 网页桌面。** `Gui` 直接连接 R1 的 `r1.desktop_port`，用浏览器访问 noVNC。它只附着到已经在运行的 Gazebo 服务端，不会再启动一个仿真；画面用软件渲染，不影响传感器的 GPU 渲染。本机不需要安装 VNC 客户端。

**RViz 仿真倍率。** 导航面板顶部显示最近 10 秒的平均仿真倍率，根据收到的 `/clock` 计算，不需要额外传输数据。第一次使用前需要在 WSL 中构建一次这个插件：`bash scripts/setup/build-workspace.sh --packages-select edgeai_navigation_rviz`。
