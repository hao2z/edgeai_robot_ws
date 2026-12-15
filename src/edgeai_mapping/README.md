# 建图与公共定位

每个建图机器人运行一个独立 SLAM Toolbox 图，经 R1 交换已接受的定位扫描。
单车是同一条流程的特例。R1 不接收原始图像，也不重新实现跨车扫描匹配。

- `config/slam_toolbox.yaml`：基础 SLAM 参数。
- `config/distributed_mapping.yaml`：多车扫描与关键帧更新参数。
- `launch/robot_mapping.launch.py`：单车 SLAM 生命周期与本地 odom 初值。
- `launch/joint_mapping.launch.py`：按车队名单请求各车 mapping profile。
- `src/upstream/`：固定上游版本的多车实现与旧库兼容修改，来源见其 README。
- `scripts/remote/slam_scan_router.py`：R1 有界扫描缓存和转发，接收端去重。
- `scripts/remote/distributed_mapping_hub.py`：参考地图、图对齐、全车冻结及图导出。

每车保留 `robotN/map`，R1 选择首个建图机器人为公共地图参考，通过相同来源、传感器和
时间戳的共有扫描计算刚体变换；不假定各图优化结果完全相同。公共 `/map` 和
`/slam_toolbox/anchor_graph` 均来自同一参考图。目标关键帧使用机器人来源标记绑定。
冻结暂停本车与外部扫描；图通过 ROS 导出，接收主机不读取另一主机的文件路径。
二进制图先用 zlib 压缩，再以 Base64 字符串传输，减少大图导出占用桥接队列；部署时同步更新导出端与接收端。

上游仍要求粗略已知起点。初始相对位置来自场景/项目配置；真机必须测量，不使用仿真真值替代。
同伴扫描过滤使用有界缓存等待扫描时刻的 TF，不会因 TF 暂未到达而直通原始扫描。
公共地图尚未形成时使用公共里程计与初始相对位置过滤，形成后切回地图位姿。
等待上限、队列容量及重试周期位于 `distributed_mapping.yaml` 的 `peer_filter`；
定位阶段对应配置位于导航包 `fleet_scan_filter.yaml` 的 `localization`。
接口包为 `edgeai_mapping_msgs`，避免要求共享 Pixi 环境升级整个 SLAM Toolbox。
已验证 native Jazzy / SLAM Toolbox 2.8.5 编译；其他发行版及真机 Pixi 尚需目标环境编译验证。

```bash
bash scripts/setup/build-workspace.sh --packages-up-to edgeai_mapping edgeai_mission
```

运行入口不变。部署和桥接边界见 `docs/distributed-deployment.md`。

`distributed_mapping.yaml` 的 `peer_filter.initial_pose_margin_m` 用于建图期间未运行 SLAM 的停车同伴，覆盖其粗略起点误差；有 SLAM 位姿的同伴仍使用 `margin_m`。这只过滤真实扫描回波，不直接修改地图栅格。
