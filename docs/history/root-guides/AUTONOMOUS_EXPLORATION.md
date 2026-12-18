> 历史说明。当前入口见 [项目首页](../../../README.md) 和 [终版总结](../../final-report.md)。

# 自主探索与救援历史基线

历史说明：本页保存此前基线，不再逐次维护。当前入口与职责见 [仓库说明](../../../README.md) 和 [文档索引](../../README.md)。

当前基线（2026-11-11）为native ROS2 Jazzy、RPP/Rotation Shim、Smac Lattice、SLAM Toolbox和前沿探索。
默认任务：robot1建图并找到S1/C1 → S1 → 最终地图交接 → 两机AMCL → C1。
建图至少达到18 m²已知面积；无前沿但未达标时有界换位补图。疑似目标独立持续感知，S1/C1成功后输出历史真值采样核验和误差。

Windows运行 Start-Autonomous-Mission.ps1；Linux运行：

~~~bash
bash edgeai.sh build
bash edgeai.sh check
bash edgeai.sh mission
~~~

- [当前成果、证据与待办](../../project-status.md)
- [Linux安装与日常命令](../../linux-quickstart.md)
- [任务树和职责](../../task-workflow.md)
- [中期要求核对](../midterm/midterm-checklist.md)
- [控制器参数](../../rpp-controller.md)、[速度联动](../../navigation-speed-limits.md)
- [手动选点测试](../../navigation-test-environment.md)、[短时诊断](../../controller-diagnostics.md)
- [前沿/观察历史基线](../autonomous-exploration-2026-10-29.md)

最新会话路径记录在runtime/latest-session.txt；实际参数见会话nav2-runtime.yaml和mission-runtime.json。
探索超时不等于探索成功，导航成功不等于救援成功，估计成功不等于真值验收。
