# 分布式部署

## Windows 本机硬件入口

实体车固定编号：`robot1=Bashful`、`robot2=Grumpy`、`robot3=Dopey`、`robot4=Happy`。
主机清单和硬件适配器使用同一编号；硬件原有域号保持0、5、3、2。
项目应用域分别为86、88、90、92，由 `hardware_interfaces.yaml` 的每车
`application_domain` 配置；部署只修改项目独立环境的域，不修改官方驱动域。

`Start-Robots.ps1` 通过 Windows 网络直接 SSH 到实体机器人，不依赖 WSL 到热点设备的路由。
主机/IP、登录名和硬件域在 `config/robot_hosts.json`，地址改变时修改该文件。
默认 Start 会检查当前工作树的部署版本，必要时同步、构建并等待 ready，再启动硬件闭环驱动；不启动 R1 协调器、不发送速度指令。
环境准备、构建、公共驱动启动、项目闭环驱动启动及数据检查均由本机通过 SSH 完成，无需到机器人终端激活环境。公共驱动和项目环境分别激活；检查在项目环境中执行，并显式指定该车的硬件 ROS 域。

```powershell
.\Start-Robots.ps1                               # 默认部署并启动四车闭环驱动，验证传感器数据
.\Start-Robots.ps1 -Action Start -Robots all -Controller official  # 显式选择四车官方后端
.\Start-Robots.ps1 -Action Status                # 进程状态；不代表传感器数据就绪
.\Start-Robots.ps1 -Action Check                 # 每车本地订阅8秒，核验传感器、内参、TF并保存摘要
.\Start-Robots.ps1 -Action Start -Robots robot3,robot4
.\Start-Robots.ps1 -Action Stop -Robots robot1   # 只停止该入口拥有的启动器
```

首次运行会准备本机 Python SSH 依赖，并按车询问密码，使用 Windows DPAPI 保存到
`%LOCALAPPDATA%/EdgeAI/robots`；更新用 `-UpdateCredential`。密码不进入命令行和日志。
Python可通过 `-Python` 或 `EDGEAI_HOST_PYTHON` 指定，依赖放在仓库忽略的 `runtime/robot-tools`。
首次SSH主机密钥保存在同目录的 `known_hosts`，后续密钥变化会报错，不自动覆盖。
操作结果保存在 `runtime/robot-hardware/<时间>/robotN.json`。

新启动的官方启动器脱离 SSH 会话保持运行，日志在机器人
`~/.local/state/TeamPlaceHolder/hardware/`，驱动分项日志仍在官方 `~/robot_logs/<时间>/`。
重复 Start 复用源码版本一致、控制器匹配且完整的驱动；该入口拥有的旧版本、不同控制器或不完整驱动会自动停止后重建/重启。源码变化时先停止自有驱动再部署，避免运行中覆盖源码。遇到尚在运行的构建，先等待结束，再按需部署当前版本。每车构建最多等待30分钟，驱动启动最多等待55秒；进程齐全后订阅8秒验证传感器，初始化期间最多采样3次，并在采样结束后再次确认驱动仍完整、控制器仍匹配，失败不会报告就绪。
Stop 按所记录 PID 和进程启动时刻确认归属，再发送 TERM，让官方启动器清理子进程；
不会接管或停止原先手动启动的实例，后者应在原启动终端关闭。

Happy 按 [12月11日部署指南](competition/Robot%20testing%20materias%20updated/KTH_Robot_Deployment_Guide_Verified_2026-12-11.docx) 保留公共启动器的专用 `robot_startup/bin/pixi`、固定旧版 Pixi 和 `CONDA_OVERRIDE_CUDA=12.4`。入口不改动这些公共文件；进入项目闭环驱动包装器时清除继承的 CUDA 覆盖值，并使用项目环境与 `~/.pixi/bin/pixi`。其他机器人不应用 Happy 的公共兼容设置。

`Check` 在机器人本地读取RGB/深度，只通过SSH返回频率、帧名、分辨率等摘要，不传输图像。
检测订阅8秒后退出。硬件原始深度与RGB可能不同尺寸；需要像素对应关系的算法应使用
`/realsense/aligned_depth_to_color/image_raw` 和对应RGB内参，不能假定原始深度已经对齐。

### 独立硬件速度闭环

`edgeai_hardware` 负责 `/cmd_vel → 左右轮目标速度 → 编码器反馈PI → 电机DutyCycles`。
导航、任务和运动测试不实现额外速度PI。参数集中在
`src/edgeai_hardware/config/wheel_velocity.yaml`，包括轮径、轮距、编码器分辨率、方向符号、
左右轮前馈/PI、占空比上限、加速度和失联超时。当前数值是初始参数，尚需现场标定。
速度相关上限（车体线速度、角速度、单轮目标/反馈速度）默认 `null`，表示不设软件上限；
`max_duty: 1.0` 使用电机协议的完整 `[-1, 1]` 范围。
加速度斜坡、反馈/指令超时清零与积分限幅仍由同文件独立配置。

直接运行 `wheel_velocity.py` 默认只读；`Start-Robots.ps1` 默认选择 `closed_loop`，会以 `--enable-motors` 启用电机输出，但不会发送运动目标。
该选择通过官方启动器已有的 `BRIDGE_WS` 参数使用项目自有速度适配器包装，
复用官方传感器与里程计，不修改公共文件。入口自动切换自己管理的旧适配器；手动启动、无归属记录的实例仍报告冲突，不自动接管。新驱动也检查是否存在其他电机指令发布者。

以下命令由现场操作者在本机 PowerShell 执行，保持物理停止装置可用：

```powershell
# Windows：默认入口完成部署、旧控制器切换、启动与数据检查。
.\Start-Robots.ps1 -Robots robot2
```

测试包含停车及反向阶段，要求检测到已启用的闭环驱动，并在反馈失效、位置/朝向异常或
Ctrl+C时结束。CSV保存在机器人项目 `runtime/motion-tests/`；
`/robotN/hardware/wheel_velocity/status` 在硬件域报告左右轮目标、测量速度和控制状态。

运动测试同样从本机发起并自动取回结果，SSH 端自动激活项目环境：

```powershell
.\Test-Robot-Motion.ps1                           # 按脚本顶部当前默认参数执行；保留本机确认
.\Test-Robot-Motion.ps1 -Preview                  # 仅预览，不连接机器人
.\Test-Robot-Motion.ps1 -Robot robot2 -Mode rotate -AngularSpeed 0.15 -Seconds 3 -Execute
.\Test-Robot-Motion.ps1 -Robot robot2 -Mode translate -Speed 0.05 -Seconds 3 -Execute
# SSH断开后只取回同一次结果，不重发运动：
.\Test-Robot-Motion.ps1 -Robot robot2 -FetchOnly -RunId 显示的RunId
.\Test-Robot-Motion.ps1 -ReportOnly               # 直接显示本机最新结果，不连接机器人
```

脚本默认执行顶部参数，由现场操作者手动运行并在本机确认机器人账户名；
`-Preview` 才是仅预览，`-ReportOnly` 和 `-FetchOnly` 不发运动请求，不需要运动确认。
入口不自动启停或切换电机后端，速度闭环驱动须已启动。
测试器不另设速度、角速度或时长上限；输入需为有限数值，运动时长为正、停车时长非负。
实际输出限制集中在硬件驱动 `wheel_velocity.yaml`，测试请求不会修改驱动限值。
CSV、机器人输出和汇总JSON返回本机 `runtime/real-motion/<RunId>/`。
结束后直接在同一命令窗口显示各阶段目标/实测速度、误差、停车速度和位置偏差。
机器人同次结果保留在项目 `runtime/motion-tests/<RunId>/`，断线不会自动重试运动。
`completed` 只表示测试流程结束，速度跟踪效果应查看 `summary.json` 中的实测均值与误差。

## 实体机器人源码部署

```powershell
.\Deploy-Robots.ps1                           # 默认准备四车项目环境并等待构建 ready
.\Deploy-Robots.ps1 -Robots all               # 显式部署全部注册车辆
.\Deploy-Robots.ps1 -Robots robot1,robot3      # 只部署选定车辆
.\Deploy-Robots.ps1 -Action Status            # building / ready / failed
.\Deploy-Robots.ps1 -Action Logs              # 各车部署日志末尾
```

本队部署目录统一为 `~/team_code/TeamPlaceHolder/`，硬件管理状态放在
`~/.local/state/TeamPlaceHolder/hardware/`。旧 `~/team_code/edgeai/` 不自动迁移或删除；
下一次部署会使用新目录，不会自动切换旧目录中正在运行的驱动。

复用官方学生环境的manifest/lock和本机包缓存，在机器人 `~/team_code/TeamPlaceHolder/environment`
建立项目独立Pixi环境，保留Jazzy、SLAM Toolbox 2.8.3和Nav2 1.3.10要求，补充编译依赖。
若没有现成 `student_ws`，自动使用随源码发送的12月11日官方每车 manifest/lock 初始化项目环境；官方发布只包含 Grumpy、Bashful、Happy，Dopey 仍需现成的每车学生环境。此回退不创建或覆盖公共 `student_ws`。
不使用sudo，不修改 `dd2419_ws`、`robot_startup`、`student_ws` 或公共驱动。
软件源解析通过仅在安装进程存活期间运行的本机回环CONNECT中转，保留HTTPS端到端校验，
不改系统DNS；不需要此绕行时可直接使用同一环境运行节点。

源码是Windows当前工作树（包括未提交源码）的部署副本，存放在机器人
`~/team_code/TeamPlaceHolder/project`，不要在该副本开发。包内不含runtime凭据、测试结果或构建产物。
构建使用统一 `scripts/setup/build-workspace.sh`，输出在 `~/team_code/TeamPlaceHolder/build`；
排除仿真与RViz插件包，关闭构建测试，保留本车导航、建图、感知、任务接口和管理节点。
前沿探索上游版本仍由既有准备脚本固定。依赖环境和构建产物不随源码同步删除。

默认部署会等待构建和导入检查结束；版本一致时复用已有环境。源码更新前停止该入口拥有的驱动，避免覆盖运行中的代码，再运行 `Start-Robots.ps1` 恢复驱动；若直接使用硬件入口，这些步骤会连续完成。断开SSH不终止后台构建。各车结果在
`~/team_code/TeamPlaceHolder/deploy-state.json`，日志在同目录 `deploy.log`；
本机本次请求结果在 `runtime/robot-deployment/<时间>/`。构建失败时修复后重新Deploy，
已运行构建不会被第二次请求覆盖。`ready` 表示构建及消息/Python导入检查通过，
不表示导航、SLAM或实体运动已经验收。部署不会启动自主任务或速度转发。

以下为排查单个节点时的可选远端命令，正常部署和硬件启动无需执行：

```bash
source ~/team_code/TeamPlaceHolder/env.sh
cd ~/team_code/TeamPlaceHolder/project
# 默认只转发传感器，不启用实体速度输出；序号按车选择。
bash scripts/ros/ros-command.sh python3 scripts/deployment/hardware_adapter.py --robot robot1
```

配置入口是 `config/deployment.yaml`。默认 distributed 启用每车独立进程管理；
原仿真入口在同一台主机模拟四个独立管理器。独立SLAM流程要求 distributed，单车也使用同一模式；
本地仿真、远端仿真与真机任务均只使用 distributed；StageManager 始终通过
RobotRuntimeClient 调用各车 robot_agent，不再保留同机直接管理 Nav2 的分支。
各车串行处理自身启停请求，已完成的相同请求直接确认；阶段切换复用已确认状态，
不会重复启停。服务响应丢失时，可由请求之后发布的完成状态确认，仍保留操作总超时。
不要在真实车上运行仿真入口。
远端仿真与真机采用同一通信拓扑：每台机器人独立 DDS 域，各自唯一桥连接 R1 router。
Gazebo 共享物理世界，但各车的传感器桥、状态发布器、agent 及其导航/SLAM/感知子进程
均在所属机器人域运行；车间数据经 R1 转发，不共享 DDS 图。
`deployment.robot_domains` 可显式指定每车域号；空表时从 `application_domain` 开始，
各车按配置顺序每次增加 2。默认远端四车为 198/200/202/204，
协调器域 196，本机监控域 194。所有阶段与会话资源在 R1 的协调器域管理。
同一容器内的 TCP 回环仍不同于真实无线网络；该模式验证跨域接口，不模拟无线丢包。
RViz 与真机监控统一订阅原生 `/tf`、`/tf_static`，保留原发布端帧名和时间戳；
不再增加监控专用 TF 汇总及重映射。
R1 遥测接收器每 2 秒发布完整的原生静态 TF 样本，供晚加入的监听器恢复全部车身固定变换；
动态 TF 不缓存重发，也不修改原始运动时间戳。

## 部署边界

| 所在主机 | 所有者与职责 |
|---|---|
| 每台机器人 | 本车驱动适配、感知、独立SLAM/定位、Nav2/恢复、前沿提取、runtime管理与遥测 |
| R1 | 显式安装会话资源、阶段编排、目标记录、地图保存、公共参考图及图对齐、同伴状态分发、任务树与LLM |
| 监控电脑 | 可直接加入应用 DDS 域看 RViz；不作为机器人控制网关 |

各机器人不依赖相互DDS发现。每车本地驱动仍保留组织者的硬件域，应用域通过本机适配器
接入。各车桥连接R1的Zenoh路由器；每车SLAM上送 `/robotN/slam/outgoing_scan`，
R1转发到其他车的 `/robotN/slam/incoming_scan`，不回送源车。R1保存每来源最后一个扫描，
周期补发以支持静止车辆晚启动；接收端按传感器和时间戳去重，缓存有上限。

每车SLAM使用固定上游实现的小范围旧版回移，保留独立 `robotN/map` 和图优化。
R1从首个建图车选择公共参考图，按共有扫描身份对齐各图，只发布一份公共 `/map` 和关键帧图。
各车根据下发对齐变换发布本地TF；不桥接整棵TF树，也不让同伴SLAM覆盖本车base TF。
各车起始相对位姿仍需测量/配置，上游不能消除这一前提。

图像在本车处理，紧凑观测逐车送往 R1 的单一目标记录器。
启动入口先将准备好的资源包交给 R1，不依赖任何机器人提供初始化配置。
R1直接提供 `/mission/stages/manage` 与 `/mapping/runtime/robot_snapshot`，各车 agent 只管理本车。
R1从各车遥测派生同伴位姿并向各车分发。资源通过ROS服务同步，JSON及YAML均重写本机路径；
规划器运动基元在接收车的 ROS 安装中解析，不能沿用监控电脑的安装路径。
分布式建图与定位的雷达过滤均使用该同伴位姿和本车TF，不依赖其他机器人的TF或协方差话题。
只过滤时间有效的同伴，数据缺失时转发原扫描；定位参数仍在 `fleet_scan_filter.yaml` 的 `localization` 节中，
分布式模式使用其中的 `enabled`、`margin_m` 和 `max_age_s`。
集成任务在 `src/edgeai_mapping/config/mapping.yaml` 选择模式；`continuous: true` 时：
所有注册车辆持续运行独立SLAM，`mapping_robots` 只决定前沿探索与初始运动名单。
中途保存地图是快照，不冻结扫描或目标关键帧，不启动第二套定位器。
搜寻、救援阶段按各自车辆名单启用导航和感知；暂停任务车辆仍保留SLAM与地图对齐。
目标随同一SLAM图的关键帧修正更新，协作停车点显著变化时取消确认后重选。
`continuous: false` 保留已保存地图的独立定位流程，适用于分离测试；
此模式冻结本车与外部扫描，参考图通过服务传输字节，定位不依赖远端文件路径。
交接时，若恢复代价图因初始TF未到达而激活失败，会在同车其他导航节点就绪后单独重试激活，
不重启已就绪的定位节点。`fleet_localization.yaml` 中的
`navigation_activation_retry_interval_s` 控制失败响应后的重试间隔（默认2秒墙钟），
`navigation_readiness_poll_interval_s` 控制状态查询间隔（默认0.5秒墙钟）；在途激活请求不会重复发送。

同文件的 `initial_pose_perturbation` 用于仿真起点先验鲁棒性测试：随机改变 Gazebo 实际摆放，
建图和任务仍使用地图配置中的标称先验，不重复给先验加噪声。参考车固定。
默认启用，非参考车X/Y独立零均值高斯采样，每轴标准差 `translation_std_m: 0.07` 米；
朝向零均值高斯采样，标准差 `yaw_std_deg: 3.33` 度。平移模长超过0.20米或朝向超过±10°则重采样；
这是待验证的压力测试范围，并非上游保证容差。`enabled: false` 关闭，`seed` 填整数可复现，
`null` 每轮生成随机种子。按车身多边形排除静态障碍和车辆重叠，最多尝试 `max_attempts` 次，
无合法摆放时启动明确报错。实验目录的 `initial-pose-perturbation.json` 记录种子、标称位置、
实际位置和误差；`use_sim_time: false` 的真机模式自动禁用人为扰动。

## 桥接选择

真实四主机采用 `bridge_mode: per_robot`，每车一个桥接到同一个 R1 router。
每台机器人通过自己的桥接入 R1，公共地图/目标/阶段接口由 R1 域产生。
不要再开一个覆盖相同 DDS 域的重复本地桥。独立机器人掉线不会断开其他三台到 R1 的桥，
也不会移除公共阶段或资源服务；R1本身仍是明确的协调服务依赖。

分布式仿真同样采用四车四桥；`session_client.py` 在 R1 启动会话时按配置创建它们。
集成任务只接受 `bridge_mode: per_robot`，不再保留单桥回退。

应用域默认值为86，可在不同主机使用相同或不同域；每车桥按其本地应用域启动。监控主机若不能直接发现各车，使用监控桥。RMW、`CYCLONEDDS_URI`、`ROS_DISCOVERY_SERVER`、
`ROS_STATIC_PEERS` 和发现范围沿用现场配置；启动器不再覆盖显式设置。
官方驱动仍留在各自原域（Grumpy 5、Bashful 0、Dopey 3、Happy 2），不要修改共享驱动配置。
`hardware_interfaces.yaml` 给出本项目的可编辑对应关系、话题与帧名；现场仍需核对内参和 TF。

## 启动各角色

Windows 真机入口职责分开：

完整任务用 `Start-Physical-Mission.ps1`。它先部署机器人和同一份 R1 协调器，
再启动硬件、各车通信/管理服务和任务监控。首次使用本轮改动时不要加 `-NoDeploy`。
确认版本未变的重复测试可加 `-NoDeploy`，仍会准备新会话并启动各车服务。
三种场景的阶段管理接口完全相同；现场只修改 `real_test.yaml` 的摆放和参与名单。

```powershell
.\Start-Physical-Mission.ps1
# 当前任务阶段及切换结果；下面的 Session 使用启动时打印的会话名。
.\R1-Coordinator.ps1 Stage -Session physical-... -Stage status
.\R1-Coordinator.ps1 Stage -Session physical-... -Stage target_search
.\R1-Coordinator.ps1 Stage -Session physical-... -Stage rescue
.\R1-Coordinator.ps1 Stage -Session physical-... -Stage task2b
.\R1-Coordinator.ps1 Runtime -Session physical-... -RuntimeOperation enable -Robots robot4
.\R1-Coordinator.ps1 Runtime -Session physical-... -RuntimeOperation disable -Robots robot4
.\Stop-Physical-Mission.ps1
```

阶段请求的 `accepted` 只表示已接受；随后用 `Stage ... -Stage status` 确认
`switching=false`、所需 `stage` 和对应运行 `phase`，或查看日志中的完成事件。
救援阶段要求搜寻已有结果；Task2B 要求定位已就绪且该会话已启用 Task2B。
停用单车不停止其他车辆的任务；车辆启用完成与定位质量核验是分别报告的状态。

- `Start-Robots.ps1`：源码部署、环境构建、底层驱动启动和传感器检查。
- `Start-Robot-Services.ps1`：部署本机桥程序及认证，启动各车桥、硬件话题/TF适配器和机器人管理节点。

```powershell
.\Start-Robot-Services.ps1
.\Start-Robot-Services.ps1 -Action Status
.\Start-Robot-Services.ps1 -Action Stop
```

默认读取 `config/arenas/real_test.yaml`，会话为 `physical-fleet`，以场地配置中的粗略起点和用车名单启动通信、管理，不直接启动任务。资源自动生成至 `runtime/sessions/physical/<session>/`；R1执行任务前仍须提供现场真实起点并接入同会话；其他会话通过 `-MissionConfig` 指定完整配置。真机自动使用 `use_sim_time: false`。车队与各阶段用车、初始 `pose`、目标ID和救援规则在 `real_test.yaml` 调整，通信和域号继承 `deployment.yaml`、`hardware_interfaces.yaml`，SSH地址继承 `robot_hosts.json`；建图/定位配置已归属 `edgeai_mapping/config/`，任务策略仍使用 `edgeai_mission/config/`。默认全部车，`-Robots robot2` 可选择单车。
`-BridgeBinary` 指定本机Linux可执行文件，默认读取 `runtime/robot-tools/zenoh-bridge-ros2dds`。
`-TokenFile` 默认 `runtime/r1-bridge.key`。无需真机安装系统包。
默认启用应用域速度转发；`-EnableMotion:$false` 可关闭。启动本身不发送速度目标。导航、SLAM、感知按阶段请求启动。
同配置重复启动不创建重复进程，改变配置前先Stop。
日志和PID位于 `~/team_code/TeamPlaceHolder/runtime/services/`。
启动结果仅确认进程存活，R1仍须检查 `/robotN/runtime/state` 和管理接口就绪。
Stop关闭本入口拥有的管理器、适配器和桥，不停止硬件驱动或R1。

2026年12月12日验证范围：四车源码构建、底层驱动、通信桥和管理进程已启动；
四车至R1的独立话题、服务、无运动Action测试通过。
默认场地配置现调用与仿真共用的任务资源生成函数，生成完整任务树和导航参数；
完整真机任务及R1同会话启动尚未实测，不能把进程启动成功视为自主任务验收。

以下是已有完整任务资源时的底层调试入口，正常服务启动使用上面的PowerShell脚本。
先在指定建图主机准备 `mission-runtime.json`，设置 distributed 与实际
`use_sim_time: false`，并使用真实起始相对位姿。各机安装相同版本的本项目和依赖。
将该 JSON 作为会话引导文件发到各机；其余运行资源由 ROS 同步。本地路径会按各机重写。

```bash
# 每车，用自己的 ID；管理器常驻，具体 profile 由阶段请求启停。
python3 scripts/deployment/runtime.py robot --config /path/mission-runtime.json --robot robot2

# 每车，现有本地密钥文件不写入仓库。连接地址在 deployment.yaml 中。
python3 scripts/deployment/runtime.py bridge --config /path/mission-runtime.json \
  --robot robot2 --token-file /path/bridge.key

# 不在任何机器人上启动公共阶段管理；由 R1 集成入口启动。

# 硬件适配器默认只有传感器输入，不发布实体速度。
bash scripts/ros/ros-command.sh python3 scripts/deployment/hardware_adapter.py --robot bashful
```

所有角色前台运行，可由各机服务管理器托管；退出管理器会关闭其拥有的 profile。
实体速度转发必须显式增加 `--enable-motion`，本机自动验证不使用该选项连接实际硬件。
R1 由共享协调器管理入口启动。两种仿真由 `session_client.py` 管理每车唯一桥；
真机由 `Start-Robot-Services.ps1` 管理每车唯一桥，不再叠加本机代理桥。推理服务依旧单独启动。

### 独立只读监控，经 R1 中转

监控固定经 R1 路由器接入，无需额外的中转开关或话题导出清单。
拓扑为 `机器人 DDS -> 每车唯一桥 -> R1 Zenoh router -> 监控桥 -> 独立监控 DDS`。
数据按实际订阅传输；通过监控启动选项和 RViz 显示项选择相机、代价图等内容。
关闭不需要的显示项可以减少订阅流量。不要为同一个 DDS 图重复启动桥。

在监控电脑的 WSL/Linux 仓库中执行（会话 JSON 和既有密钥需已在本机）：

```bash
bash scripts/ros/ros-command.sh python3 scripts/deployment/runtime.py monitor \
  --config /path/mission-runtime.json --domain 194 --token-file /path/bridge.key

# 另一终端，使用相同本地 DDS 环境与域：
ROS_DOMAIN_ID=194 bash scripts/ros/ros-command.sh rviz2
```

monitor 不接受 `--robot`，通过 R1 发现可用接口；域必须区别于应用域和协调器域。
它不启动机器人、协调器或日志服务；退出只断开本地桥。
所有桥均取消接口白名单，话题、服务与 action 按桥的发现和实际请求建立路由。
监控端也可发送指令；保留桥接认证与 ROS 域隔离。配置变更在桥重新启动后生效。
取消白名单不等于转发所有话题的全部数据，但自动订阅和发现信息仍可能增加通信量。
每车独立 DDS 图各用一个桥连接 R1，监控从 R1 转发获取信息。同一个 DDS 图不能
重复启动多个不受限的机器人桥；仿真同样使用各车独立 DDS 域和各车唯一桥。
真机和远端仿真共用 18988 入口，由独立协调器域的同一个 router 提供，监控不再另建机器人域
router。控制权状态是每秒重发的实时心跳，订阅端使用 VOLATILE，兼容两种发布端
durability；仍按新鲜度和请求返回的 command_sequence 确认控制权。
原始 TF、里程计、相机内参和定位消息直接跨桥，R1 遥测接收器默认只生成同伴位姿、
质量和核验快照，不再次重发这些原始消息，避免重复发布和旧 TF 回流。
连接地址取 `deployment.r1_endpoint`，不需要直接发现机器人。此入口与远端仿真专用
`fleet_monitor.py` 一样：使用原生 `/tf`、`/tf_static`，不再生成监控专用 TF 快照。
全局 TF 是否齐全取决于现有发布路径；独立部署下不能仅凭原始话题到达就认定 RViz TF 完整。

Zenoh ROS2DDS 桥本身使用 Cyclone DDS，不由 `RMW_IMPLEMENTATION` 切换；该变量控制
RViz/ROS 客户端。桥与监控客户端需保持兼容的 DDS 发现与安全配置。
启动器保留显式 `CYCLONEDDS_URI` 和发现环境；ROS 包装入口仅补默认值。
现场的 Fast DDS discovery server 设置不会自动配置 Cyclone 桥，应按现场网络单独配置并验证。
桥 JSON 含凭据，保存在本地 `runtime/robot-bridges/monitor-194/`，权限为 0600。

`/robotN/runtime/set_enabled`、`restart_navigation` 保持原接口，每台管理器只提供本车服务；
`/robotN/runtime/run_profile` 是 R1 阶段管理器使用的可取消 action，四车同名 profile 互不取消。
公共管理器不再在本机替其他机器人直接创建 Nav2 进程。丢失的状态明确报告 UNAVAILABLE。

## 验证范围

开发验证使用 WSL 和 R1 专用仿真容器的隔离域。相关检查位于 `tests/deployment/`，包括硬件双域适配、
四个桥的互斥路由、跨主机资源路径、四管理器和单车 profile 取消，以及目标观测与关键帧修正。
这些检查不能替代现场网络/驱动/时钟、四台实体机器人的导航验收。

2026-12-13 远端隔离仿真 `remote-20261213-003259` 使用每车独立 DDS 域与桥、R1 独立协调域，
通过建图、保存地图、静态地图定位接管、搜寻、单目标及协作救援，完成目标 1、2、3、4 后进入 Task 2B。
本轮定位交接首次成功；待机 robot4 通过本车服务启用成功。
主动关闭 robot1 的通信桥后，robot2/3/4 状态继续更新，robot4 停用请求成功，R1 与其余桥保持运行。
同轮 RViz 已实际检查地图、四车显示和仿真倍率；未连接实体机器人。
R1 管理资源由启动端显式上传，不再从某台机器人取得；单车缺失不应关闭其他车的通信或管理进程。

## 上游和旧版兼容

`edgeai_mapping/src/upstream/README.md`记录固定上游提交和本地差异。
不替换机器人共享SLAM Toolbox库；独立`edgeai_mapping_msgs`生成传输消息，构建本项目回移节点。
已在native Jazzy / Toolbox 2.8.5编译并通过三独立机器人DDS域和R1域的扫描、地图、冻结及图读回测试。
真机Pixi版本尚未取得；不宣称Humble/其他旧版本二进制兼容，须在目标环境重新编译。
完整图形仿真也使用每车独立应用域和桥，采用与真机相同的管理接口和资源传输。

## 交接与运行文件

建图就绪检查的生命周期查询间隔由 `stage_management.yaml` 的
`readiness_poll_interval_s` 控制；消息到达频率不会改变该查询上限。
建图停机或重试期间不检查旧图的更新时效，恢复就绪后重新检查。
定位图保持ROS传输接口，每个定位器启动前将图复制到本机Linux临时目录，
退出后清理，避免C++图读取器直接对Windows挂载目录发起大块读取。
这只能减少该读取路径的问题，不能解决整机内存不足。
本地仿真监督器的日志镜像失败会告警并重试，不再取消机器人任务。

## 协调器重启与监控退出

`run_coordinator.py` 保持阶段代理、遥测接收、地图汇聚及扫描路由运行；
任务协调器子进程退出后保留这些服务。通过同一协调器 ROS 域执行：

```bash
python3 scripts/remote/mission_control.py restart --session SESSION_ID
python3 scripts/remote/mission_control.py status --session SESSION_ID
# 等待 phase=WAITING_FOR_OPERATOR_STAGE，再明确选择继续的阶段：
python3 scripts/remote/mission_control.py rescue --session SESSION_ID
```

重启先请求旧协调器结束并取消其任务，确认进程退出后才启动新协调器。
已有机器人导航及定位进程、桥接不重建；新协调器恢复目标搜寻结果和任务结果记录，
等待操作员选阶段，不自动重新建图。它不承诺恢复每项进行中的任务内部进度。
旧进程未确认退出时拒绝重启，不强杀后立即接管。

导航权限的 STOP 服务以 JSON 返回实际 epoch。重复请求同一目标模式（包括 STOP）
保持幂等，不额外推进 epoch；quiesce/resume 使用服务实际返回的 epoch，后续仍可再次 STOP。
机器人状态快照过期时保留最后的 `enabled`，同时明确置 `available=false`；
不能把通信缺失当成主动禁用。救援成员在 UNAVAILABLE 期间保留已有任务归属，
但不接受新分配。这些语义不提供正在运行的任务内部步骤重放，也不能据此确认导航已恢复。

`bridge_config.py` 使用 Zenoh 1.10.2 官方支持的按接口正则查询超时：
车辆启停/导航重启、运行资源快照、SLAM图导出允许120秒，其余service保持15秒。
这避免90秒的车辆启用操作先被15秒的传输查询截断；任务执行期限仍由各任务负责。
action目标继续使用ROS的目标UUID和结果/取消协议，不因遥测缺失创建另一个同义目标。
本轮没有增加MQTT等第二套控制协议。

ROS 服务 `/mission/control/runtime_status` 和 `/mission/control/restart`
由常驻监督器提供，任务协调器退出期间仍可使用；重启客户端先核对会话 ID。
明确停止整个实验仍通过原停止入口，届时关闭桥接及机器人进程。
远端监控桥或日志服务异常退出只报告告警，不结束仿真任务。
`fleet_monitor.py` 的本地 RViz/日志窗口关闭仅断开监控。
旧 `session_client.py` 仍是本地实验启动器的任务与传输所有者，不作为独立监控入口。

导航与恢复代价图各自保留原生 Nav2 生命周期管理器，由本车 TF 就绪门控启动。
同伴车身位置优先由最新 `map→odom` 修正与里程计组合，消息时间戳使用该里程计的采样时间；
低频定位消息仅作缺少可用组合时的回退。地图修正未变化不代表车辆位置过期，
也不因定位器为 TF 设置未来时间而丢弃当前里程计。遥测使用定位配置的 `max_data_age_s`
筛选车辆观测，代价图继续按 `peer_costmap.yaml` 的 `max_age_s` 检查消息年龄。
本车启动助手在管理器明确返回失败后，全组 INACTIVE 时 RESUME；混合状态按节点执行合法的停用/清理后重新 STARTUP，避免原生 RESET 对 UNCONFIGURED 节点发出非法停用；
在途管理命令不会重复发送。启动预算使用 `navigation_launch.lifecycle_startup_timeout_s`，
重试间隔使用 `lifecycle_retry_interval_s`，启动成功后助手退出。

### 统一协调器部署

真机 `Start-Physical-Mission.ps1`、远端仿真 `R1-Simulation.ps1 Start` 和本地仿真 `Start-Autonomous-Mission.ps1`（R1 集成任务）均通过 `scripts/remote/deploy-coordinator.ps1` 检查并部署同一份 R1 协调器。源码摘要一致时跳过构建；活动任务期间禁止覆盖部署。`-NoDeploy` 显式复用已有部署。本地入口的 `-CheckOnly` 只检查，不部署；专项运动测试不触发协调器部署。

仿真入口的 `Sync`、`Build` 同样检查并更新独立协调器，避免只更新模拟机器人而留下旧版调度服务。路由域号读取 `config/deployment.yaml` 的 `coordinator_domain`。推理凭据仅由协调器侧管理，不再复制进仿真容器。

仿真容器只运行模拟器、每车独立算法和通信桥，不再内嵌协调器。两种入口共用 R1 路由端口 18988、日志和指令端口 18989，一次只运行一个集成任务。仿真容器通过 Docker 内网认证管理转发连接现有 supervisor；本机入口通过 SSH 管理同一 supervisor。停止时先取消该会话，再停机器人端，保留路由和独立推理服务。

三个集成任务入口均使用 `scripts/remote/fleet_monitor.py`：独立监控域 194 经 R1 桥订阅，实时日志取自协调器 HTTP 服务，指令窗口由该服务确认 Task2B 就绪后使用。本地集成仿真不再在机器人域直接启动 RViz，也不单独启动第二个指令窗口。真机只在时钟（`use_sim_time=false`）和隐藏仿真真值显示方面不同，专项导航测试仍保留直接 RViz 调试入口。

监控资源均由 `scripts/deployment/prepare_monitor.py` 生成。Windows 通用入口为 `Start-Mission-Monitor.ps1`，真机快捷入口只负责寻找最近会话；远端仿真下载生成的配置后复用同一入口。手动启动协调器使用 `R1-Coordinator.ps1 Start -Session ID -SessionDirectory PATH`，只上传准备好的 `session-bootstrap.json`，不上传日志、凭据和 PID；本地及远端仿真也传输这一资源包。

本地集成任务预检查会导入已安装的机器人管理依赖，防止新增 Python 模块尚未安装时四车管理进程全部崩溃。失败时按提示执行 `bash scripts/setup/build-workspace.sh --packages-select edgeai_runtime`；仅检查 ROS 包路径存在不足以确认其内容是最新版本。
