# EdgeAI Robotics Task 2B on R1

The default mission runs the coordinator and Task 2B planner on R1. The workstation runs Gazebo, ROS 2 Jazzy navigation, and the operator console. R1 runs Qwen3 text inference on an NVIDIA L4. The confirmed plan goes to the mission coordinator for execution. See [R1 startup and stage controls](fleet-task-coordination.md#r1-通信准备) for coordinator provisioning, manual stage selection, and competition records.

## Inference service

The local Windows repository provides `R1-Inference.ps1`. `Start`, `Stop`, and `Status` use the `r1` SSH alias to run `~/edgeai-inference/r1-llama.sh`. `Status` checks the process and its readiness from R1. `Reply` and the Task 2B console send inference requests over direct HTTP.

```powershell
.\R1-Inference.ps1 Start
.\R1-Inference.ps1 Reply -Prompt 'Rescue T2 first, then T1 and T3.'
.\R1-Inference.ps1 Reply -RequestFile ./scripts/llm/task2b-example-request.json -Raw
.\R1-Inference.ps1 Status
.\R1-Inference.ps1 Stop
```

The configured default is Qwen3-14B Q4_K_M. Both supported weights use the server alias `edgeai-qwen3`. For a specific run, check the response `model` in `inference.jsonl` for the reported alias. Identify the loaded weights from a matching inference service startup or status record that names `8B` or `14B`. Stop a running server before switching to `Start -Model 8B` for comparison. The service uses llama.cpp build `b12619`, CUDA 12.8, full GPU offload, Flash Attention, one slot and a 16384-token context. Thinking is enabled without a separate cap (`--reasoning-budget -1`); the example allows 8192 generated tokens across reasoning and the final JSON. Non-streaming requests wait up to 480 seconds. Treat an incomplete response or `finish_reason: length` as a failed planning attempt; do not dispatch it. Both weights are GGUF text models under `~/models/qwen3/`.

The direct endpoint for `Reply` defaults to `http://<r1.host>:<r1.inference_port>` from `config/deployment.yaml`. Use `-R1Url` if R1 exposes a different client endpoint. If you start the service with a custom `-ListenAddress`, pass the same address to `Status` for its readiness check on R1. The Bash script run directly on R1 defaults to loopback. For a new deployment, install `scripts/llm/r1-llama.sh` on R1 and provision the same bearer token in `~/edgeai-inference/api.key` (mode 0600) and local `runtime/r1-api.key` (Git ignored), or set `EDGEAI_R1_API_KEY` on the client. Use the plain HTTP endpoint on the trusted competition network.

The second prompt section describes only robot startup status, global positions, current tasks, and previous instructions with returned results or failure reasons. Only these allocation facts are supplied to the planner; lifecycle, control-authority, source-file and timing diagnostics remain internal. Position frames are identified so shared-map positions are not mistaken for arena navigation coordinates. Updating this Python collector requires the instruction service to load the new module; `SyncPrompt` only hot-updates text and the request template.

## Update the prompt during a run

Task 2B requests and direct `Reply -Prompt` requests disable thinking by default with
`chat_template_kwargs.enable_thinking=false`. An explicit `-RequestFile` retains its own settings.
The planner's JSON schema requires both `required_robots` and `robot_count` for every ordinary
rescue or navigation assignment. An empty robot list lets the coordinator select participants.
The count is the total team size, which can exceed
the number of named robots. Reinforcement instead accepts either `robot_count` (new total)
or `additional_robots` (increment), never both, together with `required_robots`.

Save edits to `scripts/llm/task2b-prompt.txt`, then run:

```powershell
.\R1-Simulation.ps1 SyncPrompt
# Equivalent entry:
.\R1-Coordinator.ps1 SyncPrompt
```

This copies only the prompt and `task2b-example-request.json` into both existing R1 deployments. It uses SSH and the existing saved credential helper, validates the uploaded files, and replaces complete files atomically in running containers. It does not build, start containers, restart services, or change the current plan. The next instruction reads the new prompt; an inference already in progress keeps its original request. Stopped deployments are updated without being started.

## Interactive and fixed runs

```powershell
.\Start-Autonomous-Mission.ps1 -Arena competition
.\scripts\llm\Open-Task2B-Console.ps1 -SessionDirectory <run-directory>
```

The launcher opens the console when Task 2B is ready. In the default `-CoordinatorHost r1` mode, the console uses the authenticated R1 command service on port 18989. R1 loads the session's current map and robot configuration, runs inference, streams output and validates the plan. Type `y` to confirm or decline to discard it. Confirmed instructions replace only work owned by explicitly assigned robots by default; unrelated work continues. Unmentioned tasks keep their navigation and completion state. Only explicitly canceled or reassigned actions wait for their own cancellation result. Completed rescue records remain available. Enter on an empty prompt closes the console. Use the second command to reopen it while Task 2B is accepting instructions. Type `:quit` to finish Task 2B.

Use `-Task2BPlan <plan.yaml>` for a fixed plan or `-DisableTask2B` to omit the stage. All mission types use the authenticated R1 command service; there is no local inference/plan-writing fallback. Recent instructions, plans and available task outcomes from the same run form the planning context.

R1 saves interactive requests and their validation state under `task2b-round-N/`. The round's `inference.jsonl` records the instruction, inference request, reported model, output and validation outcome. Round result files and `instruction-result-*.json` record execution. The Windows launcher records console events in `task2b-console.log`. Stage submissions and the workstation’s separate `local_only` truth audit follow the [R1 submission procedure](fleet-task-coordination.md#r1-通信准备). Historical runs are described in the [Task 2B experiment notes](history/task2b-experiments-2026-11-22.md).

Each inference request derives complete rescue and navigation schema branches from the JSON template. A new coordinate navigation task must include `operation: navigate` and a complete global or relative `location`; navigation cannot emit rescue radius or dwell fields. Navigation without coordinates may reference only a catalogue target or an existing target in the active plan. The generated schema is saved with the inference request; coordinate correctness and map legality still undergo normal plan validation.

The confirmation window prints the model's original JSON with line breaks, retained tasks, and requested changes separately. The final JSON is displayed once. The Windows launcher runs the HTTP instruction client inside WSL, where `prompt_toolkit` handles history arrows, cursor movement, Backspace/Delete and Home/End, including Chinese text and digits. Install `python3-prompt-toolkit` in WSL when needed. This changes local terminal input only; the client still uses the same authenticated R1 HTTP interface. Confirmation answers stay out of instruction history. Reopen the instruction window to load console edits; the simulation and coordinator can keep running.

## Mission boundary

- `integrated.xml` defines mapping, target search, map save, localization handover, fixed Task 2A rescue and optional Task 2B. Task 2B reuses the saved map and localization. Targets rescued in Task 2A can be requested again as new task instances.
- Fixed files and interactive responses use the shared plan loader to check target IDs and the dependency graph. The coordinator hands the remaining task specifications and completed target IDs to one fleet rescue action. The worker owns robot selection, parking, recovery and dwell checks. It unlocks tasks as their prerequisites succeed and reports completed goals in `completed_target_ids`, separately from the ROS action terminal status.

## Dynamic task specification

The planner may explicitly assign any registered robot. A standby robot starts its local
navigation, localization scan processing and perception before accepting rescue work.
`{"enable_robots":["robot4"],"tasks":[]}` only enables that robot and preserves the running plan.
Activation uses the shared runtime interface, runs asynchronously on R1 and is recorded in
the session. Manual enable/disable and stage lifecycle commands are described in
[fleet coordination](fleet-task-coordination.md#机器人运行时与手动生命周期控制).

Edit `scripts/llm/task2b-prompt.txt` for the English planner prompt. It is organized into mission/target catalogue, robot status and conversation history, robot availability, plan update types, robot selection/reinforcement/cancellation, global or relative locations, and dependencies, followed by a JSON output check. The three Stage 3 instruction examples come from sections 4.2–4.3 of the final rulebook; the dependency example adapts section 6.8 of Rulebook V0 to the final marker catalogue. Activation, cancellation and navigation-only examples describe this project's interface rather than additional official rules. The response schema is in `scripts/llm/task2b-example-request.json`. The console inserts the selected arena targets and configured robot names. Each task contains a numeric `target_id` and a list of numeric target IDs in `requires_success`. Use an empty list for a task with no prerequisites and list each target at most once. `competition_dependencies.yaml` illustrates sequential and parallel dependencies. To probe the schema directly, copy `task2b-example-request.json` and replace its user message. Optional `robots` scopes the task to those configured robot names. Omit it or use an empty list to consider the full configured task fleet, subject to runtime eligibility. `rescue_type` selects single or cooperative rescue. `operation: navigate` completes on positional navigation arrival. `operation: rescue` applies stationary rescue checks. Heading verification is disabled in the current arena rules.

Virtual targets use a new ID of at least 100000 and a `location`. Use `{"x":2.5,"y":3.0}` for arena coordinates or `{"relative_to":1,"east_m":1.0,"north_m":0.0}` for an offset from an existing target. `arena` has east +X and north +Y, with the primary robot's initial pose defining the origin and north. The coordinator publishes `map -> arena` and saves the reference in `mission-reference.json`. RViz uses a north-up orthographic arena view. Gazebo uses an overhead camera with the same north convention.

Location validation rejects nonfinite values, missing references, occupied or unknown target cells, out-of-map positions and invalid robot scopes. Parking geometry and normal navigation validate body clearance and reachability. Start occupancy and temporary peer blockage remain recoverable navigation failures. Unrepresented requirements are rejected before the current plan is interrupted.

Ready normal and cooperative targets share the fleet’s navigation slots. The dispatcher compares ready work using approach distance and reserves two slots by default for each cooperative target. Task 2B can explicitly override `robot_count`; Stage 2 cooperative rescue remains two robots. Cancel all unfinished work with `{"action":"replace_all","tasks":[]}`; cancel selected targets with `{"action":"cancel_target","cancel_targets":[10],"tasks":[]}`.

### Updating an ongoing task

`action: assign` replaces unfinished work owned by the named `required_robots`, preserving unrelated unfinished work. Completed tasks are removed from the active plan immediately; their satisfied dependencies are removed from remaining tasks. Historical outcomes stay in the audit records and are never merged into new work. An explicit new assignment can revisit the same target. `action: append` explicitly queues more work or reinforces an existing task. `action: replace_all` replaces the entire plan. Stop a robot with `{"action":"cancel_robot","cancel_robots":["robot1"],"tasks":[]}`. Stopping a participant cancels its associated unfinished group; unrelated groups continue. Canceling a prerequisite also cancels its retained unfinished dependents, so the resulting plan has no dangling dependency IDs. The stopped robot stays excluded until a later explicit assignment. An empty command is a no-op, never an implicit stop. Fixed task-list files may omit the action. `robots` remains a candidate pool; `required_robots` names vehicles that must participate. Optional `radius_m` and `dwell_s` override completion conditions for that task. Otherwise its existing conditions are retained.

For example, the planner can interpret “Send robot 3 to help the ongoing rescue at TC1” as:

```json
{"action":"append","tasks":[{"target_id":10,"update":"reinforce","additional_robots":1,"required_robots":["robot3"],"requires_success":[]}]}
```

The merger retains the current participants, adds one required participant and preserves other targets. It rejects impossible fleet counts and conflicting robot scopes. A new group holding period begins under the updated conditions. Explicit changes beyond the default two-car rescue must use the organizer-provided completion criteria. `task2b-active-plan.json` supplies the current plan and states to the LLM; `task2b-live-update.json` and its applied acknowledgement trace the running dispatcher's update. These are session artifacts, not manually edited configuration.

When a plan changes, the worker fences affected robots and targets before sending cancellation. It keeps processing terminal results and unaffected tasks, then releases old ownership and applies the new revision. It acknowledges the revision only after the switch; old work cannot be dispatched during that wait. Intentional cancellation does not consume navigation failure retries. Virtual navigation goals are taken from the prepared map-coordinate specification. Assignment timeouts report each robot's filtering reason (readiness, retry state, map clearance, peer footprint or reservation conflict).
