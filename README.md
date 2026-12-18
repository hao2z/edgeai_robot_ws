# EdgeAI Multi-Robot Exploration and Rescue

A distributed ROS 2 system for autonomous exploration, target localization and multi-robot rescue. Each robot runs perception, SLAM/localization, navigation and hardware control. An **Edge Node** maintains shared information, allocates tasks and runs the language model. A **Monitor Workstation** provides deployment, RViz and logs.

The project was developed for the KTH Edge AI & Robotics Challenge. It was [tested on four real robots](#tested-on-real-robots) and used in the final competition. The main remaining issue reported after the competition concerns the robot's own rescue-completion checks.

Start with the **[developer overview and results](docs/final-report.md)**, then use the **[documentation index](docs/README.md)** for deployment and configuration.

## Technical highlights

- **Distributed deployment.** Each robot has its own DDS domain and Zenoh bridge to the Edge Node. Robot agents own local processes, while the coordinator assigns work through task interfaces. Physical missions and simulations share the coordination and monitoring pipeline.
- **Targets that follow map updates.** SLAM Toolbox supplies mapping and localization. Project extensions associate target observations with source keyframes so graph corrections can update target coordinates. Later observations can refine the estimates.
- **Shared fleet allocation.** Frontier generation supplies candidate goals and alternative approaches. Fleet dispatch uses availability, distance, reservations and failure history to allocate exploration and rescue work. Single and cooperative rescue share the allocation structure.
- **Robot-local navigation and recovery.** Nav2 provides State Lattice planning, RPP tracking and Rotation Shim alignment. Project extensions add peer costs, yielding and recovery selection. Mission and task behavior trees define sequencing and retry policy.
- **Interactive task updates.** Qwen3 through llama.cpp produces constrained JSON plans. Validation precedes execution. Instructions can select robots, introduce dependencies, cancel work, request reinforcement or specify coordinate goals.

The [developer overview](docs/final-report.md#open-source-components-and-project-extensions) identifies the upstream libraries and project extensions. The [module guide](docs/module-boundaries.md) describes ownership and reuse boundaries.

## Tested on real robots

The system ran on four physical robots provided by the organizers (Grumpy, Bashful, Dopey and Happy), with coordination and the language model on the challenge's Edge Node. It was not only run in simulation. The team tested it on site on 13 and 15 December 2026 and used it in the final competition on 18 December. Altogether there were more than 40 physical sessions; many of them were short start-up and debugging runs.

| Simulation (four robots) | Physical competition run (Stage 1 map) |
|---|---|
| ![Four-robot RViz navigation interface](docs/assets/final/rviz/four-robot-navigation.png) | ![Map built by the robots during the final competition](docs/assets/final/competition-stage1/map-preview.png) |

Results recorded on the real robots include:

- **15 December:** mapping of the test arena, detection of physical ArUco targets, a completed single-robot rescue, and a completed two-robot cooperative rescue (after failed attempts and retries).
- **15 December:** the English instruction *"cooperatively rescue the target located at (0, 1.5)"* was turned into a two-robot task in about 2.4 s. Both robots then drove to the coordinate and completed the 10 s dwell.
- **18 December (final):** exploration, map saving, localization handover and localization of all five targets. A single-robot rescue requested through a language instruction passed the 10 s dwell check at about 0.49 m from the target.

These results come from the software's own records, which use estimated poses. Organizer grades and independent measurements are not included. In the final, the cooperative rescue checks did not pass. The [developer overview](docs/final-report.md#recorded-results) analyses this, and the [field-test comparison](docs/competition/rulebook-vs-real-tests-2026-12-15.md) (in Chinese) lists the 15 December sessions in detail.

## Multi-robot operation

The simulation capture above shows robot models, navigation paths, local obstacle costs and target markers. Physical missions and simulations use the same coordination and monitoring pipeline.

### From instruction to task plan

The following instruction and model reply were recorded during a physical session.

> assign Grumpy to rescue target S1. At the same time, organize a cooperative rescue at target C2 using two of the remaining robots.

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

The reply resolves Grumpy to `robot2` and delegates the cooperative team selection to the scheduler. Both tasks are eligible concurrently, subject to availability. Recorded inference took 2.82 s. Execution was later interrupted by mission cancellation. The [full examples](docs/final-report.md#recorded-instruction-and-model-response) include submission context and a separate software-reported completion result.

## Entry points

Run commands from the repository root. Physical entry points deploy code and start real hardware. Check the fleet configuration and physical setup before running them.

| Mode | Start | Stop |
|---|---|---|
| Physical mission | `./Start-Physical-Mission.ps1` | `./Stop-Physical-Mission.ps1` |
| Local simulation with remote coordination | `./Start-Autonomous-Mission.ps1` | `./Stop-Simulation.ps1` |
| Remote simulation with local monitoring | `./Start-Remote-Simulation.ps1` | `./Stop-Remote-Simulation.ps1` |
| Manual navigation test | `./Start-Navigation-Test.ps1` | `./Stop-Simulation.ps1` |

Inference is managed separately. See [Task2B](docs/r1-task2b.md). Physical mission shutdown keeps the hardware stack by default. See [deployment](docs/distributed-deployment.md) for a complete handover.

```bash
bash scripts/setup/build-workspace.sh
bash edgeai.sh check
bash edgeai.sh test
```

Installation and command details are in the [Linux guide](docs/linux-quickstart.md) and [Windows entry points](docs/windows-entrypoints.md). Keep this repository as the source tree. Build outputs use the configured user cache. The [WSL Bash Button](tools/vscode-wsl-runner/README.md) runs Bash files from a Windows VS Code window.

## Configuration

| Concern | Location |
|---|---|
| Scene, task membership, targets and rescue rules | [config/arenas](config/arenas/) |
| DDS domains and bridge endpoint | [deployment.yaml](config/deployment.yaml) |
| Physical host connections | [robot_hosts.json](config/robot_hosts.json) |
| Hardware topics, geometry and wheel control | [hardware configuration](src/edgeai_hardware/config/) |
| Planning, tracking, costmaps and recovery | [navigation configuration](src/edgeai_navigation/config/) |
| Stage and task trees | [mission configuration](src/edgeai_mission/config/) |
| Prompt, schema and instruction console | [scripts/llm](scripts/llm/) |
| Organizer coordinates and submission identity | [competition_submission.yaml](config/competition_submission.yaml) |

The competition deployment used the environment provided at **R1**. R1 is a deployment-specific proper name. Architecture documentation uses Edge Node for the server role. Existing `R1-*.ps1` filenames and the `r1` SSH alias remain operational identifiers.

See [module boundaries](docs/module-boundaries.md) before changing ownership or dependencies. Generated resources, credentials and full run logs are kept in ignored directories. Older designs are in [history](docs/history/README.md).
