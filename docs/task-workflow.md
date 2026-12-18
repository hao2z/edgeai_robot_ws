# Task Workflow and Interfaces

The [developer overview](final-report.md) describes the architecture and results. Package ownership is defined in [module boundaries](module-boundaries.md).

## Default integrated flow

1. Mapping requests SLAM and exploration capabilities for the selected robots. Frontier candidates go to fleet dispatch.
2. Save the map and its reference resources.
3. Prepare localization and confirm the capabilities needed by the selected participants.
4. Search for missing targets and export target observations.
5. Allocate single and cooperative rescue work through fleet dispatch.
6. Accept Task2B plans and apply dynamic allocation and dependency updates.

The authoritative stage order, conditions and compatibility branches are in [integrated.xml](../src/edgeai_mission/config/integrated.xml). Mapping configuration can select continuous SLAM. Competition stage timing, freezing and approved recovery use the stage/submission management interfaces.

## Calls and results

| Caller | Receiver | Purpose |
|---|---|---|
| Mission coordinator | ExecuteTask Action | Request a task and receive feedback/result |
| Mission tree | ManageStage Action | Request map saving, localization or capability changes |
| Edge Node runtime client | Per-robot agent | Enable capabilities and confirm applied state |
| Task dispatcher | Robot navigation endpoint | Send goals, cancel and handle terminal results |
| Nav2 tree | Planner, controller and behavior servers | Execute paths, yielding and recovery |

Definitions are in [edgeai_interfaces](../src/edgeai_interfaces/). Stage management uses `/mission/stages/manage`. Per-task navigation endpoints are listed in [navigation profiles](navigation-task-profiles.md).

Task trees advance operations implemented by the task executors. Candidate generation and dispatch live in the corresponding Python modules. Polling processes feedback, budgets and task conditions. Navigation completion feeds the rescue region, stop and dwell checks.

## Diagnosis

Start with `mission-events.jsonl` and `mission-result.json`, then inspect task results, unit events and per-robot logs. Track request acceptance, capability readiness, navigation termination and task completion separately.

The field assessment identified rescue-completion consistency as remaining work. See the [developer overview](final-report.md#remaining-work). Match logs with their effective configuration and deployed source version. Earlier implementations are retained in [history](history/README.md).
