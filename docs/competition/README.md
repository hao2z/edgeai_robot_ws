# 最终比赛资料与当前接入

核对日期：2026-12-10。邮件来源：
[12月4日规则草案](https://mail.google.com/mail/u/?authuser=ypfree59%40gmail.com#all/1a24117403d8f7c4)、
[12月8日部署材料](https://mail.google.com/mail/u/?authuser=ypfree59%40gmail.com#all/1a2566be694dc54a)。
12月8日邮件没有新版规则书；12月4日附件与本目录规则书 SHA256 一致。
比赛暂定12月18日上午，具体时间和场地尚未确认。

## 新资料相对之前的变化

| 内容 | 之前项目/邮件信息 | 12月8日材料及本次处理 |
|---|---|---|
| 标记边长 | 普通仿真与感知默认200 mm | 黑色方形含边框160 mm；已调整感知、常用场景和模型。错用200 mm会使PnP尺度约高估25% |
| 标记与目标 | T1/T2/T3=1/2/3，TC1/TC2=10/11 | 采用下表；更新场景、LLM示例及固定计划 |
| 安装高度 | 开发场景中心约240 mm | PDF建议中心约350 mm、垂直且面向可接近方向；常用场景已调整，水平位置未变 |
| 救援要求 | 0.5/0.7 m，开发停留2 s | 正式仍要求10 s，无新增朝向要求；保留开发2 s，官方目录记录10 s |
| 本体基础能力 | 12月4日称缺少速度控制和里程计 | 新指南已有硬件启动器、odometry和velocity_adapter，不应重复启动第二套底盘控制 |
| 机器人通信 | 之前讨论可采用Fast DDS Discovery Server | 新指南实际使用各车固定域、Cyclone DDS；里程计HTTP上行、JSON命令经现有反向隧道下行 |
| 测试网络 | 早期参考KTH-IoT配置 | 测试可用笔记本热点；IP现场查询，比赛网络由组织方配置，不能套用旧IP |
| 部署方式 | 一般ROS工作区构建 | 附带脚本仅支持已有依赖的单个ament_python包；不是本项目多包/C++部署器，指南也明确其非强制 |

官方目录：[competition_targets.yaml](../../src/edgeai_mission/config/competition_targets.yaml)。
目录没有真实位置；正式比赛开始前选用实际部署的目标子集，不应假定十个目标全部存在。

| Marker ID（程序ID） | 官方目标名称 | 类型 |
|---|---|---|
| 1 | S1 | single |
| 2 | C1 | cooperative |
| 3 | S2 | single |
| 4 | S3 | single |
| 5 | S4 | single |
| 6 | C2 | cooperative |
| 7 | C3 | cooperative |
| 8 | S5 | single |
| 9 | S6 | single |
| 10 | C4 | cooperative |

S1/C1等是物理目标名称，不是独立的任务阶段。Task 2B送给模型的名字与数字ID须来自本轮配置，
例如“S2”是 marker ID 3，不能直接取名字后面的数字2。
中期场景保留原始配置；普通场景使用官方映射，但场景位置仍是开发用例，不是真实比赛布局。

## 已取得的原始资源

- [标记说明和打印页](resources/2026-12-08/ArUco_Targets.pdf)
- [部署及交接指南](resources/2026-12-08/Robot_Deployment_Guide.docx)
- [原始部署脚本](resources/2026-12-08/deploy_student.sh)、[原始清理脚本](resources/2026-12-08/cleanup_student.sh)

脚本原样保存，没有运行，也没有因此修改任何共享机器人。
上游参考已下载到忽略的 `runtime/final-rules-audit/`：
[硬件仓库指定提交](https://github.com/KTH-CAS-UAV/robp_robot/tree/fa66fc66bdce2ff77c77c54005ce7c7d8f5bcab4)
及其传感器/接口子模块、[去年学生项目](https://github.com/andrearitossa/grumpy/tree/f9967463a967e956386480fd2efaf6564ab7509e)。
硬件仓库主目录主要是Git子模块；单独下载顶层并不包含驱动。
未使用的机械臂子模块存在 Windows 不接受的 `:Zone.Identifier` 文件名，未完成检出；
所需的 interfaces、launch、Phidgets、LiDAR、USB camera 子模块已按指定提交取得。

## 真机接口与尚待完成的接入

新指南给出的共享配置如下。域号、端口、驱动及Pixi配置不得在交接时随意修改。
下表按指南顺序列出，不自动指定项目中的robot1..robot4映射。

| 机器人 | 登录用户 | 本体ROS域 | Edge侧控制端口（仅回环） |
|---|---|---|---|
| Grumpy | grumpy | 5 | 8767 |
| Bashful | bashful | 0 | 8777 |
| Dopey | dopey | 3 | 8787 |
| Happy | happy-wheels | 2 | 8797 |

共享 `~/robot_startup/robot_start.sh --all` 已包含传感器、里程计、静态TF与速度适配器。
数据包括 `/odom`、`/lidar/scan`、`/realsense/color/image_raw`、
`/realsense/depth/image_rect_raw`、`/phidgets/imu/data_raw`；控制输入为 `/cmd_vel`。
相机内参、TF帧名、消息类型及时间戳仍需现场只读核对后，适配至本项目每车命名空间。

共享HTTP接收端口为8765，接收选定里程计字段；它不自动发布Edge ROS话题，也不包含激光和图像。
现有JSON命令示例验证了PING和零速度STOP，不能据此认定已支持本项目的导航/阶段Action。
项目的Zenoh桥仍负责其ROS Topic/Service/Action通信，不应被上述基础遥测通道替代。
未经组织方确认不覆盖共享启动器或额外建立同名反向隧道；不使用组织方root账户。
Happy的临时CUDA环境绕过仅按指南在确有需要的会话中使用，不写入公共配置。

正式部署还需要：隔离安装本项目多包/C++依赖，确认控制消息类型、TF与时钟一致，验证只存在
一套最终底盘控制源，再进行现场导航验收。本次没有连接、启停或驱动实体机器人。

## 未被新邮件消除的规则问题

- 规则正文/总览为6/8/8分钟，速览表为8/6/6分钟，仍需组织方澄清。
- 正式停留10秒；仿真当前按用户要求保留2秒。
- 第一阶段可在未找齐目标、未完整覆盖时结束；冻结评估快照后才能进行获批恢复。
- 第二阶段单/协作分别要求一/两台；第三阶段可动态要求更多机器人，额外完成标准由指令或组织方给出。
- 手动导航和改定位等只适合开发调试，不能在正式自主阶段用RViz人工补做；第三阶段输入原始英文指令。
- 禁止故意碰撞；当前仿真unchecked兜底不能直接视为正式真机可用策略。

完整规则及提交要求以原始文档为准，任务流程说明见[任务层协调](../fleet-task-coordination.md)。
