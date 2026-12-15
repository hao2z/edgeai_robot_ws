# 项目配置

`arenas/` 统一存放真机与仿真的场地配置：车辆及各阶段参与名单、初始位姿、目标和场地障碍。
真机入口是 `arenas/real_test.yaml`；仿真按地图使用对应的 `robots_*.yaml`、`targets_*.yaml`。

`robot_hosts.json` 是真机 SSH 连接入口：机器人编号、设备名、IP (`host`)、登录账户
(`username`) 和硬件 ROS 域 (`domain`)。地址变化时修改这里；启动、部署、运动测试共用该文件，
分步入口也支持 `-Config` 指定其他主机清单。密码不写入配置，首次输入后保存在当前 Windows
用户的 `%LOCALAPPDATA%/EdgeAI/robots/<账户>.credential.xml`，使用 `-UpdateCredential` 更新。
SSH 主机密钥保存在忽略的 `runtime/robot-tools/known_hosts`。

`deployment.yaml` 定义各车应用通信域与 R1 桥接端点，不指定公共管理机器人。R1 的 SSH 地址/账户
由本机 SSH 配置中的 `Host r1` 定义，与机器人主机清单分开。

算法和硬件参数继续由各 ROS 包维护：导航在 `src/edgeai_navigation/config/`，建图及定位在
`src/edgeai_mapping/config/`，任务规则在 `src/edgeai_mission/config/`，硬件接口及驱动在
`src/edgeai_hardware/config/`。仿真专用 IMU 参数保留在 `src/edgeai_simulation/config/`。

仿真构建时会将场地 YAML 安装到 simulation 包的资源目录，安装后的 launch 仍通过包资源路径加载。
本目录保存配置源文件；生成的会话参数和日志写入 `runtime/` 或测试结果目录。
