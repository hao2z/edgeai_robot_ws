# 本机运行产物（不提交）

- sessions/physical/<session>/：真机场地生成的任务树、导航与阶段资源。
- sessions/simulation/<session>/：统一准备入口的仿真会话资源。
- robot-tools/：本机SSH依赖、主机密钥和桥程序缓存。
- robot-hardware/、robot-services/、robot-deployment/、real-motion/：既有操作记录，保留历史路径。
- remote-simulation/：远端监控与日志同步；仿真原入口的完整运行日志仍在tests/results/runs/。
- archive/tools-20261212/：本轮归档的未引用临时脚本，index.txt列出文件。

根目录现有key、PID、最新会话指针及桥配置保持原路径，避免破坏运行管理。
这里不存放正式源码；运行管理源码位于src/edgeai_runtime/，部署程序位于scripts/deployment/。
