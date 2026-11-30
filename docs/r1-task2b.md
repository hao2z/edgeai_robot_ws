# EdgeAI Robotics Task 2B on R1

The robot project runs ROS 2 Jazzy and Nav2 in WSL/Gazebo. R1 runs text inference on an NVIDIA L4. The interactive simulation stage converts the operator's instruction into a validated rescue plan on R1, then gives it to the mission coordinator after confirmation.

## Inference service

The local Windows repository provides `R1-Inference.ps1`. `Start`, `Stop`, and `Status` use the `r1` SSH alias to run `~/edgeai-inference/r1-llama.sh`. `Status` checks the process and its readiness from R1. `Reply` and the Task 2B console send inference requests over direct HTTP.

```powershell
.\R1-Inference.ps1 Start
.\R1-Inference.ps1 Reply -Prompt 'Rescue T2 first, then T1 and T3.'
.\R1-Inference.ps1 Reply -RequestFile ./scripts/llm/task2b-example-request.json -Raw
.\R1-Inference.ps1 Status
.\R1-Inference.ps1 Stop
```

Qwen3-14B Q4_K_M is the default. Stop a running server before switching to `Start -Model 8B` for comparison. The service uses llama.cpp build `b12619`, CUDA 12.8, full GPU offload, Flash Attention, one slot and a 16384-token context. Thinking is enabled without a separate cap (`--reasoning-budget -1`); the example allows 8192 generated tokens across reasoning and the final JSON. Non-streaming requests wait up to 480 seconds. Treat an incomplete response or `finish_reason: length` as a failed planning attempt; do not dispatch it. Both weights are GGUF text models under `~/models/qwen3/`.

The direct endpoint for `Reply` defaults to `http://130.237.11.123:18080`. Use `-R1Url` if R1 exposes a different client endpoint. If you start the service with a custom `-ListenAddress`, pass the same address to `Status` for its readiness check on R1. The Bash script run directly on R1 defaults to loopback. For a new deployment, install `scripts/llm/r1-llama.sh` on R1 and provision the same bearer token in `~/edgeai-inference/api.key` (mode 0600) and local `runtime/r1-api.key` (Git ignored), or set `EDGEAI_R1_API_KEY` on the client. Use the plain HTTP endpoint on the trusted competition network.

```powershell
.\Start-Autonomous-Mission.ps1 -Arena competition
```

When the Windows launcher reaches Task 2B, a separate terminal asks for the instruction. Review the generated plan and type `y` to dispatch it, or reject it and enter a new instruction. Pass `-DisableTask2B` for a Task 2A only run or `-Task2BPlan` to run a fixed plan without opening the console. For a WSL-only launch, set `EDGEAI_TASK2B_INTERACTIVE=true` and, after the run directory contains `task2b-ready`, run `python3 scripts/llm/task2b-console.py <run-directory> --url http://130.237.11.123:18080` in a second terminal.

The instruction console streams R1's reasoning text and generated JSON. It still validates the full JSON before allowing confirmation. After a plan finishes, the terminal prints the outcome and accepts a follow-up instruction. The console sends recent instructions, generated plans and recorded task outcomes from the same run with each request. Reopening the console restores that context. The history payload is limited to 6000 UTF-8 bytes to leave room for the response, and prior model reasoning stays in the local experiment logs. Type `:quit` at the prompt to finish Task 2B; an empty line closes only the console. If the Windows console closes while Task 2B is active, reopen it with `./scripts/llm/Open-Task2B-Console.ps1 -SessionDirectory <run-directory>`. Each round saves its instruction, plan and result under `task2b-round-N/`. The round's `inference.jsonl` records each prompt, returned reasoning, raw output, and any rejected or incomplete response. Launch details go to `task2b-console.log`.

Use `R1-Inference.ps1 Status` to check the running model and readiness. The server logs are in `~/edgeai-inference/server.log`. Stop the server after testing to release the shared GPU.

## Mission boundary

- `src/edgeai_mission/config/integrated.xml` runs mapping, target search, map save, localization handover and the fixed Task 2A rescue stage. The optional Task 2B simulation stage reuses the same map, localization and rescue Actions.
- `src/edgeai_mission/scripts/prepare_mission.py` validates the optional YAML plan against the active arena manifest. It validates target IDs, prerequisite references and cycles. Target type comes from the manifest.
- `src/edgeai_mission/src/mission_coordinator.cpp` schedules ready tasks. Ready single-robot targets can be batched so the existing dispatcher can assign distinct robots. Cooperative rescue takes one target and uses both robots. `requires_success` is satisfied only by the corresponding completed physical target in the current task instance.
- `/mission/tasks/single_rescue/execute` and `/mission/tasks/cooperative_rescue/execute` take `ExecuteTask` goals with a request `task_id` and `target_ids`. Results report `completed_target_ids`, ROS terminal status, and JSON details. The task workers own robot selection, parking, navigation recovery, final heading and dwell checks.

Interactive and fixed plans use the same fields: numeric `target_id` and numeric `requires_success` (an empty list for a task with no prerequisites). Each physical target appears at most once per plan. In the competition simulation, T1/T2/T3 have IDs 1/2/3 and TC1 has ID 10. `competition_dependencies.yaml` demonstrates T2 first, then T1/T3, then TC1 after both succeed. Treat the map and target manifest as inputs to the interpreter rather than assumptions in the prompt. Keep explicit precedence separate from priority. The current schema implements success dependencies and opportunistic parallel dispatch.

The LLM should emit only the structured mission plan. Validate it before dispatch and record the original instruction, plan, model version, validation result and actual task outcomes. Keep movement, recovery, robot selection and pairing in the existing coordinator and task trees. A failed task cannot satisfy a success dependency. Task 2B rescues are fresh task instances even when the same markers were rescued in Task 2A.

Copy `task2b-example-request.json` and replace the user message to test a new instruction. R1 returns `target_id` and a list of numeric target IDs in `requires_success`. The shared loader converts these to internal task IDs for both interactive plans and files passed with `-Task2BPlan`. `Reply -Prompt` is a general chat probe and does not apply the planner schema.

The R1 directory contains a `reference/` snapshot of the specific interfaces, scheduler and tests from the workstation. It is a development reference and has no Gazebo or ROS 2 runtime setup. The upstream workstation repository remains the source of truth. The optional simulation stage supports both interactive and fixed plans. See the [experiment results](history/task2b-experiments-2026-11-22.md) for intent matching and execution results. Official Task 2B repositioning and full on-robot validation are still pending.
