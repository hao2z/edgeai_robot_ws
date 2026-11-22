# EdgeAI Robotics Task 2B on R1

The robot project runs ROS 2 Jazzy and Nav2 in WSL/Gazebo. R1 runs text inference on an NVIDIA L4. The next integration step is to translate the organizer's natural-language mission into a validated rescue plan on R1, then give that plan to the existing mission coordinator.

## Inference service

The local Windows repository provides `R1-Inference.ps1`. It uses the `r1` SSH alias and communicates with the service over SSH. The remote controller is `~/edgeai-inference/r1-llama.sh`.

```powershell
.\R1-Inference.ps1 Start
.\R1-Inference.ps1 Reply -Prompt 'Rescue T2 first, then T1 and T3.'
.\R1-Inference.ps1 Reply -RequestFile ./scripts/llm/task2b-example-request.json -Raw
.\R1-Inference.ps1 Status
.\R1-Inference.ps1 Stop
```

Qwen3-14B Q4_K_M is the default. Stop a running server before switching to `Start -Model 8B` for comparison. The service uses llama.cpp build `b12619`, CUDA 12.8, full GPU offload, Flash Attention, one slot and a 16384-token context. Thinking is enabled without a separate cap (`--reasoning-budget -1`); the example allows 8192 generated tokens across reasoning and the final JSON. Non-streaming requests wait up to 480 seconds. Treat an incomplete response or `finish_reason: length` as a failed planning attempt; do not dispatch it. Both weights are GGUF text models under `~/models/qwen3/`.

The OpenAI-compatible endpoint is `POST http://127.0.0.1:18080/v1/chat/completions` on R1, with model alias `edgeai-qwen3`. For a local HTTP client, open a second terminal and forward the loopback port:

```sh
ssh -o ExitOnForwardFailure=yes -N -L 127.0.0.1:18080:127.0.0.1:18080 r1
```

Use `GET /health` to check readiness and `GET /v1/models` to list the model. The server logs are in `~/edgeai-inference/server.log`. Stop the server after testing to release the shared GPU.

## Mission boundary

- `src/edgeai_mission/config/integrated.xml` runs mapping, target search, map save, localization handover and the fixed Task 2A rescue stage. The optional Task 2B simulation stage reuses the same map, localization and rescue Actions.
- `src/edgeai_mission/scripts/prepare_mission.py` validates the optional YAML plan against the active arena manifest. It validates task IDs, target IDs, prerequisite references and cycles. Target type comes from the manifest.
- `src/edgeai_mission/src/mission_coordinator.cpp` schedules ready tasks. Ready single-robot targets can be batched so the existing dispatcher can assign distinct robots. Cooperative rescue takes one target and uses both robots. `requires_success` is satisfied only by the corresponding completed physical target in the current task instance.
- `/mission/tasks/s1/execute` and `/mission/tasks/c1/execute` take `ExecuteTask` goals with a request `task_id` and `target_ids`. Results report `completed_target_ids`, ROS terminal status, and JSON details. The task workers own robot selection, parking, navigation recovery, final heading and dwell checks.

The editable plan fields are `id`, `target_id` and optional `requires_success`. `id` names a task instance. `target_id` names the arena's physical marker. In the competition simulation, T1/T2/T3 have IDs 1/2/3 and TC1 has ID 10. `competition_dependencies.yaml` demonstrates T2 first, then T1/T3, then TC1 after both succeed. Treat the map and target manifest as inputs to the interpreter rather than assumptions in the prompt. Keep explicit precedence separate from priority. The current schema implements success dependencies and opportunistic parallel dispatch.

The LLM should emit only the structured mission plan. Validate it before dispatch and record the original instruction, plan, model version, validation result and actual task outcomes. Keep movement, recovery, robot selection and pairing in the existing coordinator and task trees. A failed task cannot satisfy a success dependency. Task 2B rescues are fresh task instances even when the same markers were rescued in Task 2A.

Copy `task2b-example-request.json` and replace the user message to test a new competition instruction with the same planner prompt and schema. `Reply -Prompt` is a general chat probe; it does not apply that schema. Check the generated target set and dependencies against the instruction before using the JSON as a plan. JSON is accepted by the YAML plan loader.

The R1 directory contains a `reference/` snapshot of the specific interfaces, scheduler and tests from the workstation. It is a development reference and has no Gazebo or ROS 2 runtime setup. The upstream workstation repository remains the source of truth. The current optional stage is a simulation workflow that uses editable plans. See the [experiment results](history/task2b-experiments-2026-11-22.md) for intent matching and execution results. The LLM-to-coordinator transport, official Task 2B repositioning and full on-robot validation are future integration work.
