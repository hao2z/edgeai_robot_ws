# Developer Overview and Results

## Scope

This project integrates exploration, target localization, fleet scheduling and rescue execution across physical robots and an Edge Node. It was developed in simulation and deployed for the KTH Edge AI & Robotics Challenge.

This document describes the implementation, the available run evidence and the extension points. The post-competition field assessment identifies rescue-completion checks as the main remaining issue. Organizer grades and independently measured rescue outcomes have not been added to the repository.

## Deployment roles

| Role | Responsibilities | Main implementation |
|---|---|---|
| Robot | Hardware adaptation, perception, SLAM/localization, navigation and process management | `edgeai_hardware`, `edgeai_perception`, `edgeai_mapping`, `edgeai_navigation`, `edgeai_runtime` |
| Edge Node | Shared map reference, target registry, task scheduling, inference and result export | `edgeai_mission`, `scripts/remote`, `scripts/llm` |
| Monitor Workstation | Source editing, deployment, operator commands, RViz and log collection | Root PowerShell entry points and monitoring tools |

The deployed Edge Node used the environment provided at **R1**. R1 is the proper name used for that deployment environment. The `r1` SSH alias and `R1-*.ps1` filenames refer to it. Organizer robot IDs such as `R1_grumpy` belong to a separate robot-ID convention.

```mermaid
flowchart LR
  PC[Monitor Workstation] -->|SSH deployment and management| EDGE
  PC <-->|Monitor bridge and log service| EDGE
  subgraph ROBOT[Each robot]
    HW[Hardware and odometry] --> AD[Topic and TF adapter]
    AD --> SLAM[SLAM / localization]
    AD --> VISION[Target observations]
    AGENT[Robot agent] --> NAV[Nav2 navigation and recovery]
    AGENT --> SLAM
    AGENT --> VISION
    NAV --> DRIVE[Wheel velocity controller]
    DRIVE --> HW
  end
  ROBOT <-->|DDS and per-robot Zenoh bridge| EDGE
  subgraph EDGE[Edge Node]
    HUB[Map reference and graph alignment] --> SCHED[Mission tree and fleet dispatch]
    TARGET[Target registry and anchors] --> SCHED
    LLM[Language model and plan validation] --> SCHED
  end
```

Each bridge connects to the configured Edge Node endpoint. The bridge routes ROS topics, services and actions. Robot agents own local processes. The fleet scheduler allocates work, and each robot executes navigation through its own Nav2 stack. Network and resource ownership are described in [distributed deployment](distributed-deployment.md).

## Execution flow and interfaces

The default integrated tree performs mapping, map saving, localization handover, target search, fixed-rule rescue and Task2B. Continuous SLAM is a configuration option. The selected scene defines robot names and membership for mapping, search and rescue. See [integrated.xml](../src/edgeai_mission/config/integrated.xml) and [mapping.yaml](../src/edgeai_mapping/config/mapping.yaml).

| Boundary | Interface | Completion condition |
|---|---|---|
| Mission to task executor | `ExecuteTask` Action | Task result, including partial completion and failure reason |
| Mission to stage manager | `/mission/stages/manage`, `ManageStage` Action | Requested stage operation reaches a terminal state |
| Edge Node to robot agent | `/robotN/runtime/run_profile`, `/robotN/runtime/set_enabled` | Profile feedback or confirmed capability state |
| Robot status to scheduler | `/robotN/runtime/state` | Current-session status and availability |
| Task executor to navigation | Per-task `NavigateToPose` endpoints | Navigation result and cancellation confirmation |
| Navigation to hardware | Velocity command through the configured output chain | Encoder-feedback wheel control |

Interface definitions are in [edgeai_interfaces](../src/edgeai_interfaces/). Navigation endpoint names and policy overrides are documented in [navigation profiles](navigation-task-profiles.md).

The task tree owns task order and retry policy. Candidate generators compute possible goals. The dispatcher reserves and assigns goals. The navigation access layer owns the execution slot and cancellation handshake. Robot-local lifecycle management prepares the selected capabilities. A navigation result then feeds the task's region, stop and dwell checks.

## Open-source components and project extensions

| Component | Reused capability | Project contribution |
|---|---|---|
| [ROS 2](https://www.ros.org/) | Topics, services, actions, TF and lifecycle | Robot namespaces, task interfaces and runtime management |
| [Nav2](https://docs.nav2.org/) | Planning/control servers, costmaps, behaviors and collision monitoring | Task policies, peer layers, yielding, recovery selection and action adapters |
| [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox) | Scan matching, pose-graph optimization, mapping and localization | Source-aware scan integration, keyframe export and distributed reference management |
| [BehaviorTree.CPP](https://www.behaviortree.dev/) | Tree execution, blackboard and XML | Mission/task trees and application-specific nodes |
| [frontier_exploration_ros2](https://github.com/mertgulerx/frontier_exploration_ros2) | Frontier extraction and exploration candidates | Passive candidate output, alternative approaches and footprint filtering |
| [OpenCV](https://docs.opencv.org/4.x/d5/dae/tutorial_aruco_detection.html) | ArUco detection, PnP and image processing | Observation fusion, suspect targets, keyframe binding and re-observation updates |
| [Zenoh ROS 2 DDS Bridge](https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds) | Cross-domain ROS routing | Deployment topology, authentication and query-timeout configuration |
| [Qwen3](https://github.com/QwenLM/Qwen3), [llama.cpp](https://github.com/ggml-org/llama.cpp) | Language model and inference server | Prompt, constrained JSON, plan validation and live instruction handling |
| [Gazebo](https://gazebosim.org/docs/harmonic/getstarted/) | Physics and sensor simulation | Robot models, test arenas and experiment entry points |

Navigation combines Smac State Lattice, Regulated Pure Pursuit and Rotation Shim. The repository includes upstream fixes and adapters, including a vendored RPP fix. Review the [navigation sources](../src/edgeai_navigation/src/) and [vendor directory](../src/vendor/) when upgrading dependencies. The frontier build pins upstream commit `11864e4ac6789dc81fd71bad51e43339c01deca2` before applying the project adapter.

Organizer hardware provides device drivers and raw odometry. The project adds topic/frame adaptation and a feedforward-plus-PI wheel velocity controller using encoder feedback. Parameters are in [hardware configuration](../src/edgeai_hardware/config/).

## Implementation choices

### Candidate generation and allocation

Exploration publishes frontiers with alternative approach positions. Fleet dispatch considers robot state, distance, reservations and failure history. Rescue uses the same allocation structure for single and cooperative targets. Robot-local recovery handles navigation failures, while task dispatch decides whether to change a goal, retry or replace a robot.

### Target coordinates through map updates

Observations use image-time TF. A background operation associates observations with source keyframes. Updated graph poses move the associated target estimates, and later observations can replace inconsistent earlier estimates. Map freezing preserves the target reference used for handover. Calibration and association errors remain relevant. See [target anchoring](target-map-anchoring.md).

### Natural-language task updates

The model receives the target catalogue, fleet state and conversation context. It produces a JSON plan containing robot constraints, dependencies, coordinate goals and task updates. The validator checks the plan before execution. Fixed-rule rescue and Task2B share the allocation and execution code. See [Task2B](r1-task2b.md).

### Runtime state and handover

Robot agents serialize local management operations and publish applied state. Clients filter by session and reuse confirmed activation. Lifecycle queries run asynchronously. An outstanding transition keeps one owner, and fresh state is read after it completes. Task activation waits for the selected robots' required capabilities. The remaining management limitations are listed below.

### Recorded instruction and model response

The following examples come from the physical session `physical-20261218-104329-624`. Instructions are reproduced as entered. Model replies retain their original fields with formatting added for readability. The recorded model alias is `edgeai-qwen3`; thinking was disabled for these requests. A portable extract includes the submitted plans and available execution results in [llm-examples.json](assets/final/llm-examples.json).

#### Explicit assignment and automatic team selection

Round 5 instruction

> assign Grumpy to rescue target S1. At the same time, organize a cooperative rescue at target C2 using two of the remaining robots.

Model response

```json
{
  "action": "assign",
  "tasks": [
    {
      "target_id": 1,
      "requires_success": [],
      "required_robots": ["robot2"],
      "robot_count": 1
    },
    {
      "target_id": 5,
      "requires_success": [],
      "required_robots": [],
      "robot_count": 2
    }
  ],
  "enable_robots": ["robot2"]
}
```

The reply maps Grumpy to `robot2`, S1 to target 1 and C2 to target 5. The empty required-robot list delegates cooperative team selection to the scheduler. Empty dependency lists allow both tasks to become eligible together, subject to robot availability. The recorded inference elapsed time was 2.82 s. The submitted plan also retained an earlier target 2 task. Execution was later interrupted by mission cancellation, so this example demonstrates plan generation and submission with an incomplete execution outcome.

#### A recorded completion result

Round 1 instruction

> robot1 rescue target 5

Model response

```json
{
  "action": "assign",
  "tasks": [
    {
      "target_id": 5,
      "requires_success": [],
      "required_robots": ["robot1"],
      "robot_count": 1
    }
  ]
}
```

The coordinator submitted this as a single-robot task, overriding target 5's default cooperative participation. The recorded inference elapsed time was 3.89 s. The round returned the following software result after its rescue checks. Interpretation of a named robot as a one-robot team should be reviewed when changing the instruction policy.

```json
{
  "round": 1,
  "states": {"target_5": "succeeded"},
  "success": true
}
```

This completion result uses estimated robot and target poses. The rescue-check limitations discussed below apply to this record.

## Recorded results

The local synchronized session `physical-20261218-104329-624` contains the following evidence. A portable extract with hashes is in [evidence-summary.json](assets/final/evidence-summary.json). Full logs are not in the repository; the team keeps them locally under `runtime/sessions/physical/physical-20261218-104329-624/logs/`.

| Operation | Recorded result | Interpretation |
|---|---|---|
| Exploration | Success, with 12 assignments comprising 6 succeeded, 3 failed and 3 cancelled | Frontier execution included recovery, failure and cancellation paths |
| Map saving | Successful stage operation | A save was acknowledged. Independent map accuracy was not measured here |
| Localization handover | Ready, with robot3 verified for the current stage | The event records the selected participant |
| Target search | Targets 1–5 localized, missing list empty | Search had zero additional assignments because targets were already available |
| Rescue activation | robot1, robot3 and robot4 active, no unavailable entries | Multiple robots became available to the rescue executor |
| Task2B round 1 | target_5 succeeded with a recorded 10 s dwell | This instruction used single-robot rescue. Estimated distance was about 0.491 m against a 0.5 m limit |
| Later rounds | Rounds 2–4 paused, round 5 interrupted by mission cancellation | The session ended with `Mission canceled` |

Target 5 is cooperative in the default catalogue. Task2B can change participation requirements, and this result used a single robot. Completion was assessed from estimated map poses. The field assessment reported problems with the system's rescue checks. Organizer-confirmed outcomes should be added alongside these records when available.

### Cooperative dwell checks in the final session

None of the cooperative rescues in this session was confirmed by software. The two-robot check timed out after its 30 s limit seven times (six attempts at target 2, one at target 5), each time with the same reason: `Pose sample stale or before navigation completion`. The single-robot rescue of target 5 in the same session passed its check, so the robots were localized and their odometry was arriving.

The check runs on the Edge Node (`check_joint` in `src/edgeai_mission/scripts/task_units.py`). For each cycle it takes the older of each robot's newest odometry stamp and newest `map → base_footprint` TF stamp, and it requires that sample to be at most `max_data_age_s` (0.5 s) old in the Edge Node's clock and newer than the moment navigation finished. The recorded reason covered both conditions, and the per-robot ages were not logged, so the session cannot tell which one held the check back. Two explanations fit the evidence and neither has been confirmed:

- **Stale localization TF while parked.** If a stationary robot's localizer stops refreshing `map → base_footprint`, its newest TF ages past 0.5 s even though odometry keeps arriving. The single-robot check searches its odometry history for the newest sample that TF can still cover, which may be why it tolerated the same condition.
- **Clock offset between robots and the Edge Node.** Robot messages carry robot timestamps, while the check measures age in the Edge Node's clock. An offset of more than about 0.5 s would make every sample look stale.

Since the competition, the check reports the two conditions separately, and the timeout event lists the odometry and TF age of each robot. A future field run can therefore tell the two explanations apart. The check's behaviour is unchanged.

Earlier physical sessions on 15 December contain single-target rescue, two-robot cooperative rescue and virtual-coordinate task records. Their conditions and limitations are documented in the [rulebook and field-test comparison](competition/rulebook-vs-real-tests-2026-12-15.md).

### Competition map export

The figure below renders the frozen Stage 1 PGM from the same competition session. Its 137 × 128 cells use a resolution of 0.05 m. The metadata origin is `[-0.637, -0.635, 0]`, and the export manifest identifies the coordinate frame as `arena`.

![Competition Stage 1 map in arena coordinates](assets/final/competition-stage1/map-preview.png)

The PGM and YAML hashes match the frozen export manifest. The preview uses nearest-neighbor grayscale rendering and metric axes. Occupancy values are preserved. The grid bounds include unknown margins, so image dimensions do not directly measure the arena dimensions or map accuracy.

Developers can load the original [map.pgm](assets/final/competition-stage1/map.pgm) with [map.yaml](assets/final/competition-stage1/map.yaml). Session, source and checksums are recorded in [provenance.json](assets/final/competition-stage1/provenance.json). Export begin/end timestamps describe the export operation and do not establish official stage duration.

### Multi-robot RViz interface

![Four-robot RViz navigation interface from a recorded simulation](assets/final/rviz/four-robot-navigation.png)

This original simulation screenshot shows four robot models, navigation paths, local obstacle costs and target markers in the project's RViz interface. The expanded robot1 group exposes the individual display topics. It was captured from `remote-20261211-four-domains-02`, as identified by the window title. The scene and robot poses belong to that simulation. The physical competition map is documented separately above. Screenshot provenance and checksum are in [provenance.json](assets/final/rviz/provenance.json).

## Reuse and development

| Change | Configuration or code | Required inputs |
|---|---|---|
| New robot hardware | [hardware configuration](../src/edgeai_hardware/config/) | Topics, TF, geometry, encoders and motor interface |
| New scene or rescue rules | [arena configuration](../config/arenas/) | Initial poses, target catalogue, task membership, region and dwell requirements |
| New network deployment | [deployment.yaml](../config/deployment.yaml) | Host addresses, domains and bridge endpoint |
| Navigation policy | [navigation configuration](../src/edgeai_navigation/config/) | Map, localization TF, sensor sources and task overrides |
| Task sequencing | [mission tree](../src/edgeai_mission/config/integrated.xml) and [task trees](../src/edgeai_mission/config/tasks/) | Stage conditions, task goals and result handling |
| Model or instruction format | [LLM tools](../scripts/llm/) | Server configuration, prompt, schema and plan validation |

Keep hardware, task/scene and deployment settings separate when extending the system. Reuse the installed packages and existing Action boundaries. Generated session files show the effective configuration. Build changes through `bash scripts/setup/build-workspace.sh`, then synchronize every affected host. See [module boundaries](module-boundaries.md) and [test scope](../tests/README.md).

## Remaining work

- Align rescue-completion checks with the physical reference point, pose uncertainty, stop conditions and continuous dwell. Use field measurements to distinguish delayed completion from boundary errors.
- Resolve the cooperative dwell stall described above. First measure the robot–Edge Node clock offset and the parked TF age with the new diagnostics. Then either synchronize clocks or let the cooperative check pair odometry with interpolated TF, as the single-robot check does. Data freshness should not silently reset dwell time.
- Consolidate runtime operations around explicit operation identity, progress and terminal results. Define duplicate-request and reconnection behavior.
- Reduce historical compatibility branches after migrating their callers. Keep one owner for each robot capability and each task execution slot.
- Track upstream versions and patch purposes. Compare performance with the same fleet size, phase and sensor load.
- Add organizer-confirmed results and compare the retained competition map with independently measured arena geometry.

## Evidence retention

Source, configuration and maintained documents belong in Git. Credentials, generated resources and full logs remain in ignored storage. Cleanup retained physical competition sessions and compressed older simulation/test output. The archive index and checksums are in `runtime/archive/project-finalization/cleanup-receipt.json`.

The documentation update was checked for local links and source consistency. It included no new physical execution test.
