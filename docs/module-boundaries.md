# Module Boundaries

Use the [developer overview](final-report.md) for architecture, dependencies and run evidence. This page defines ownership and extension points.

| Package | Responsibility |
|---|---|
| `edgeai_hardware` | Hardware interfaces and encoder-feedback wheel velocity control |
| `edgeai_runtime` | Robot-local processes, capability management, resources, telemetry, clock and planar transform utilities |
| `edgeai_interfaces`, `edgeai_mapping_msgs` | Shared task, stage and mapping interfaces |
| `edgeai_mapping` | SLAM/localization, source keyframes, graph export and handover |
| `edgeai_exploration` | Frontier, suspect-target and camera-coverage observation candidates |
| `edgeai_perception` | Target observations, fusion and map anchoring |
| `edgeai_navigation` | Nav2 policies, costmap plugins, yielding, recovery and navigation access |
| `edgeai_mission` | Stage/task trees, fleet allocation, task conditions and failure handling |
| `edgeai_simulation`, `edgeai_robot_description` | Worlds, robot models and simulated sensors |
| `edgeai_navigation_rviz` | Monitor panel and navigation interaction |

Edge Node services also use `scripts/remote` and `scripts/llm`. See [distributed deployment](distributed-deployment.md) for their placement.

## Ownership

- The mission layer composes mapping, exploration, perception and navigation capabilities. Candidate generation computes goals and returns data to dispatch.
- Each `robot_agent` owns its robot's processes. The Edge Node requests capabilities through ROS interfaces. Nav2 lifecycle managers handle their managed nodes.
- Navigation access owns one execution slot and confirms cancellation before takeover. The navigation tree handles robot-local recovery and yielding. Dispatch handles goal replacement and task results.
- Perception consumes source-keyframe interfaces. SLAM owns its internal pose graph.
- Hardware adapters provide sensor and TF inputs. Simulation provides corresponding upper-level interfaces. Session preparation selects the clock policy.

## Extension rules

Scene membership belongs in `config/arenas`. Network placement belongs in `config/deployment.yaml`. Navigation overrides belong in `edgeai_navigation/config/navigation_tasks`. Algorithm defaults belong with their owning package.

Reuse existing Task and Action boundaries when adding behavior. Import installed Python packages. Shared utilities should avoid dependencies on task-specific code. Rebuild and synchronize affected hosts after changing C++ plugins or public interfaces.

Historical single-robot and serial-rescue branches remain in parts of the implementation. Migrate their callers before removal. Select checks by the affected behavior using the [test guide](../tests/README.md).
