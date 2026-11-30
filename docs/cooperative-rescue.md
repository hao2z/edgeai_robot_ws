# 双机器人协作救援

两车共享地图和时钟，各自使用机器人命名空间执行导航。集成任务和独立协作测试均使用 `src/edgeai_mission/config/tasks/fleet_rescue.xml`。

## 阶段与职责

定位接管由任务协调器或独立测试准备。联合救援任务根据已定位的协作目标生成面向目标的停车候选，检查车身净空及两停车位的分离距离。有空闲车即可派发，第二台车空闲后再按其位姿选择兼容停车位。

协作停车候选由 Nav2 在接到导航目标后实际规划。可恢复的导航失败由 Nav2 尝试让路或脱困。若导航最终失败，终点占据或越界会排除旧点。无路径或控制器无进展时，先保留旧点并检查近处同伴。疑似阻挡的同伴仍忙时，失败车等待 `parking_recovery.busy_peer_wait_s`。同伴空闲后重试原点，由 Nav2 按需请求退让。等待超时可尝试自行移开，再重试原点。普通错误重试仍失败才换点。

两台车到位后，用共同的新鲜采样检查救援距离、朝向、定位、停车和连续停留。必要时逐台末端修正并重新检查。短暂数据错序可保留已确认的停留时间。成功后附加仿真真值核验与误差，详见[真值诊断](simulation-truth.md)。

停车派发位于 `mixed_rescue.py`，共同验收与末端修正由 `task_units.py` 及其协作适配器执行。

## 参数与使用

初始相对位姿和 AMCL 收敛门槛在 `src/edgeai_mission/config/fleet_localization.yaml`。停车、导航重试和共同停留在同目录的 `cooperative_rescue.yaml`。次数配置表示额外重试，运行快照记录包含首次的尝试上限。

`parking_radii_m`控制每个停车点距目标的候选距离（默认0.50/0.55/0.60m），超过`radius_m-position_margin_m`的距离被排除；当前上限0.55m，因此0.60m候选不启用。`min_separation_m`控制两停车点之间的最小距离。`parking_peer_clearance_m`控制配对停车位的车身净空。`yaw_tolerance_rad`独立控制协作救援任务层共同停留的朝向检查；Nav2救援到点检查器目前仍共用单救援配置中的角度容差。

~~~bash
bash edgeai.sh mission
# 协作救援专项，使用已有运行配置及真值场景；不等于比赛独立Part2
bash edgeai.sh cooperative --params /path/to/nav2-runtime.yaml
~~~

定位就绪后，导航支持节点每0.1仿真秒发布两车带时间戳的地图位姿。各自的全局和局部代价地图在膨胀层之前加入对方矩形车身。新位姿到达时重算旧区域，过期后撤下矩形，静态地图和激光障碍层继续工作。开关、边距和数据时限在`peer_costmap`。导航树按2Hz墙钟频率检查剩余路径；发现失效即重规划，有效路径的到期阈值为10秒。这是对实时占据的响应，不能保证两车在窄通道会主动让行。

## 协作定位的机器人回波过滤

两台AMCL分别使用`/scan_localization`、`/robot2/scan_localization`，由`fleet_scan_filter.py --localization`双向过滤。按扫描时间戳查询对方车身到本机激光的TF，删除终点落在对方矩形车身及0.05m余量内的回波（置NaN，不虚构身后空闲空间）。导航代价地图继续使用原始`scan`；建图的`scan_slam`仍使用原有粗略相对位姿过滤，与此模式独立。

参数在`src/edgeai_navigation/config/fleet_scan_filter.yaml`的`localization`段；`enabled: false`可恢复原始AMCL输入。只有两台AMCL位置/角度不确定度均达标、两台`map→odom`足够新鲜且扫描时刻TF存在时才过滤。初始未收敛、TF缺失/过旧等情况原样转发，保证定位能启动；不使用最新TF替代历史扫描TF。过滤依据定位估计，协方差小不等于真值准确，不能保证消除全部相互干扰。

运行时两机目录分别生成`localization-scan-filter.yaml`、`amcl-localization.yaml`，后者记录实际AMCL输入。`cooperative-nav.log`中的`LOCALIZATION_SCAN_FILTER`每5秒记录过滤帧数、删除点数、扫描/TF年龄和降级原因。2026-11-10已验证双向ROS过滤、位置更新、启动/不确定度/陈旧数据降级及开关接线，未以新Gazebo协作测试验证定位改善幅度。

## 证据和边界

当前轮次摘要见 [项目状态](project-status.md)。输出为cooperative-events.jsonl、cooperative-result.json、cooperative_rescue-task.log和task-unit-events.jsonl。

最终车身能容纳不代表两条行驶路线一定互不阻挡；未实现另一车未来停车位置的预留和窄通道预约。估计距离与任务成功需另行对照真值及碰撞证据。SLAM/目标如何一致修正见 [地图绑定](target-map-anchoring.md)。

[11月7日实施与修复历史](history/cooperative-rescue-2026-11-07.md)保留旧轮次描述，当前职责以本文及 [任务流程](task-workflow.md) 为准。
