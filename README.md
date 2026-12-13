# EdgeAI Robot Workspace

A ROS 2 workspace for a realistic differential-drive robot in Gazebo, with RViz visualization, LiDAR, an RGB-D camera, and SLAM toolbox mapping.

## Environment

- Ubuntu 24.04 (x86-64).
- Gazebo Harmonic.
- ROS 2 Jazzy managed by **Pixi**, using the RoboStack Jazzy and conda-forge channels in `pixi.toml`.
- Pixi installed and available on `PATH`; a graphical desktop for Gazebo and RViz.

The manifest and lockfile define the workspace dependencies. Use the Pixi environment for ROS commands and builds; the instructions below do not require sourcing `/opt/ros/jazzy/setup.bash`.

## Install and build

```bash
git clone --branch zyq https://github.com/hao2z/edgeai_robot_ws.git
cd edgeai_robot_ws
pixi install --locked
pixi run colcon build --symlink-install
```

Run these commands from the repository root. Rebuild after changing package resources or adding configuration files.

## Start the simulation

From the repository root:

```bash
./start_sim.sh
```

The script resolves the workspace relative to its own location, activates Pixi, sources `install/setup.bash`, launches `simulation_real.launch.py`, and opens RViz with `realistic_robot.rviz`. It requires a completed build and does not depend on a fixed home-directory path. Press **Ctrl+C** in its terminal to stop the launched session.

The launch file loads `edgeai_robot_real.urdf.xacro`, starts the world in `worlds/empty.sdf`, spawns `edgeai_robot_real`, and starts the ROS–Gazebo bridge and robot transforms. The old simple model and its launch script have been removed; `start_sim.sh` is the current entry point.

The single-robot autonomy package below uses live SLAM for localization and Nav2 for navigation. The separate midterm Part 2 runner uses AMCL on a prepared map for two independently namespaced robots. This team repository is forked from `dongjw-hit/edgeai_robot_ws`.

## ROS commands in another terminal

In each additional terminal, enter the cloned repository and activate its environment:

```bash
cd /path/to/edgeai_robot_ws
pixi shell
source install/setup.bash
```

Replace `/path/to/edgeai_robot_ws` with your clone location. The following commands assume this setup and a running simulation.

### Main topics

| Topic | ROS message type | Purpose |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Robot velocity commands |
| `/odom` | `nav_msgs/msg/Odometry` | Wheel odometry; corrected to the chassis reference in the autonomy demo |
| `/tf` | `tf2_msgs/msg/TFMessage` | Dynamic transforms, including `odom` → `base_footprint` |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | Fixed robot and sensor transforms |
| `/joint_states` | `sensor_msgs/msg/JointState` | Simulated joint states |
| `/scan` | `sensor_msgs/msg/LaserScan` | LiDAR scan |
| `/camera/image` | `sensor_msgs/msg/Image` | RGB image |
| `/camera/depth_image` | `sensor_msgs/msg/Image` | Depth image |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | Camera calibration |
| `/camera/points` | `sensor_msgs/msg/PointCloud2` | RGB-D point cloud |
| `/clock` | `rosgraph_msgs/msg/Clock` | Simulation time |
| `/map` | `nav_msgs/msg/OccupancyGrid` | Occupancy map when SLAM toolbox is running |

The saved RViz configuration uses `odom` as its fixed frame. To inspect available topics:

```bash
ros2 topic list
ros2 topic echo /odom --once
```

### Move and stop

In clear space, publish a slow forward command:

```bash
ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.1}, angular: {z: 0.0}}'
```

Stop the publisher with **Ctrl+C**, then explicitly send a zero velocity command:

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.0}, angular: {z: 0.0}}'
```

Stopping the publisher alone should not be treated as a robot stop command.

## Mapping with SLAM toolbox

Keep the simulation running. In another prepared terminal at the repository root:

```bash
ros2 launch slam_toolbox online_async_launch.py \
  slam_params_file:="$PWD/src/edgeai_robot_description/config/slam_toolbox.yaml" \
  use_sim_time:=true
```

The repository configuration uses `/scan`, `base_footprint`, `odom`, and `map`, with mapping mode enabled and a map resolution of 0.05 m. Simulation time comes from the bridged `/clock` topic. The simulation startup script does not start SLAM automatically.

In RViz, set **Fixed Frame** to `map` after SLAM starts and add a **Map** display for `/map`. Drive slowly through free space to collect scans and revisit previously observed areas. Avoid sustained contact with walls or obstacles.

### Save the occupancy map

While SLAM is running and `/map` is available, use another prepared terminal at the repository root:

```bash
mkdir -p maps
ros2 run nav2_map_server map_saver_cli -f "$PWD/maps/my_map" \
  --ros-args -p use_sim_time:=true
```

This writes `maps/my_map.yaml` and its associated map image. Choose a new basename for each map you want to preserve. These files are occupancy-map exports, not a serialized SLAM toolbox pose graph for resuming a mapping session.

The package also contains `src/edgeai_robot_description/maps/edgeai_arena.yaml` and its map image. Saving `maps/my_map` does not overwrite the packaged map.

## Known limitation: odometry drift during collisions

In the reported movement tests, normal straight driving stayed synchronized between Gazebo and RViz, and an explicit stop command stopped the robot. When the robot contacted a wall or obstacle, its physical motion in Gazebo stopped while `/odom` continued changing and the robot in RViz continued moving.

The current `/odom` source is the Gazebo DiffDrive plugin. Treat this odometry as an estimate rather than collision-corrected ground truth: wheel motion under contact or slip can diverge from actual displacement. The observed collision drift remains unresolved. Stop the robot when it becomes blocked, avoid driving into obstacles during mapping, and do not interpret continued RViz movement as physical motion in Gazebo. SLAM is not a guarantee that this behavior is corrected.

## Repository layout

```text
pixi.toml / pixi.lock                 Pixi environment and dependency lock
start_sim.sh                         Simulation + RViz entry point
src/edgeai_robot_description/
  launch/simulation_real.launch.py   Realistic simulation and bridges
  urdf/edgeai_robot_real.urdf.xacro   Current robot model
  worlds/empty.sdf                   Simulation world
  rviz/realistic_robot.rviz           RViz configuration
  config/slam_toolbox.yaml           Mapping parameters
  maps/                             Packaged map resources
```

## 单机器人基线验收

运行 `./scripts/run_single_robot_baseline.sh --gui` 可自动完成传感器、TF、前进/转向/停止、SLAM、地图导出和重新加载验收。省略 `--gui` 仅运行服务器。流程会创建独立仿真并自动关闭，结果保存到忽略提交的 `artifacts/`。详见 [中文基线说明](docs/single_robot_baseline_zh.md)。

## 单机自主闭环

用户提供的 `competition_rooms.sdf` 已通过左上房间自主救援的 8 项验收：从空白地图探索、绕行进房、识别室内目标并连续停留 3 秒；独立真值检查无障碍重叠。探索通行间距为 0.40 m，整圈旋转观察间距为 0.60 m。运行 `./scripts/run_autonomy_demo.sh --scenario rooms --gui`，详见 [房间场景实测记录](docs/competition_rooms_review_zh.md)。两个 0.75 m 入口仍未完成通行验收。原 SDF 保持不变，练习标记只加在测试副本中。

运行 `./scripts/run_autonomy_demo.sh --gui`，可启动未知地图探索、ArUco 视觉定位、Nav2 导航和普通救援连续停留演示。`--scenario east` 可换一个目标安装位置，`--scenario behind` 验证初始被障碍物遮挡的背面目标和自主绕行。任务不读取 Gazebo 真值；独立测试器在执行后核对定位、障碍间距和救援结果。所有标记/救援参数均为练习参数，详见 [中文自主闭环说明](docs/autonomy_closed_loop_zh.md)。

## Midterm demonstration (in validation)

See [中文中期运行说明](docs/midterm_zh.md) for the new arena, fresh-mapping Part 1, two-robot Part 2, evidence files, and validation limitations. Run `./scripts/run_midterm.sh --part all --gui` after building. This runner is separate from the original practice demo; passing unit tests alone does not establish midterm acceptance.

## Task 1 development

Run `./scripts/run_task1.sh` for one-robot exploration from an empty map (GUI on, requested 2x simulation). It continues beyond the first confirmed targets and exports a versioned map/target handover. See [Task 1 中文说明](docs/task1_zh.md) for completion criteria, marker configuration and validation limits.

## Final Stage 2 local simulation

Run `./scripts/run_stage2.sh --handover artifacts/<stage1-run>/part1` for the four-robot practice arena. See [Stage 2 本地四车救援](docs/stage2_zh.md) for frozen inputs, explicit simulated start poses, joint dwell checks and current limitations.
