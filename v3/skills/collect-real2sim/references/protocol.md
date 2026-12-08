# Agent bridge protocol

Run `python -m autocollect serve` from the v3 directory. Use the token file printed at startup; do not put its value into Git, logs, prompts or screenshots. The server binds127.0.0.1 by default. Reuse an existing transport for remote forwarding. Before real work, identify the authorized controller/camera backend; archived executors are not automatically authorized or portable.

Prefer the persistent worker with an existing, reviewed device plugin. It is bound to one run and never opens SSH itself:

```bash
python -m autocollect worker --run-id RUN_ID --plugin /existing/device_worker.py:create --token-file /server/run-directory/access.token --execute
```

A factory returns an object with `handlers: {kind: callable(payload, context)}` and optional `close()`. Each handler emits events through `context.emit(...)`, checks `context.cancelled` / `context.check_cancelled()` between bounded device operations, and returns the existing task result. Stop the backend on cancellation and emit a `type: stop_ack` event with actual feedback; throwing an exception alone is not a physical stop. Never initialize a second controller, reconnect SSH or retry a command with an unknown result. Physical capture errors should return status=interrupted and evidence so the existing checked-resume path can act. The runner keeps 1s heartbeats independently, serializes device handlers and overlaps pure scene handlers. Heartbeat delivery failure cancels handlers and stops new claims.

The lower-level agent CLI remains available for integration:


```bash
python -m autocollect agent next --url http://127.0.0.1:8765 --token-file /server/run-directory/access.token
python -m autocollect agent heartbeat --task-id TASK --token-file /server/run-directory/access.token
python -m autocollect agent event --task-id TASK --json-file /server/event.json --token-file /server/run-directory/access.token
python -m autocollect agent complete --task-id TASK --json-file /server/result.json --token-file /server/run-directory/access.token
```

`GET /api/agent/next?run_id=RUN_ID&kinds=infer_scene,handeye` can filter by run and handler capabilities; unfiltered legacy calls still work. The endpoint claims one queued task and returns run_id,task_id,kind,payload,cancel_requested. Never start a second independent controller while one owns the robot. Keep a bounded heartbeat loop alive while doing long work; default heartbeat deadline10s. `POST /api/agent/tasks/{id}/{heartbeat,event,complete,fail}` returns cancel_requested and pending user answers. Worker heartbeat sends no device command and creates no SSH. When cancel_requested is true, stop the actual backend through its supported stop path, preserve fault evidence and acknowledge; do not claim the HTTP cancel flag proves physical stop.

Questions from any task use event JSON:

```json
{"type":"question","id":"check_fci","title":"Please enable FCI in Desk and confirm."}
```

The GUI shows the question and accepts free text. A later heartbeat returns `answers.check_fci`. Wait for a real reply; elapsed time is not permission. Do not send messages outside this app without separate authorization.

## Tasks

1. **infer_scene** (60s; overlaps preflight/handeye): inspect both global images and declared view directions. Return `{"scene":...}` with objects,operation_regions,context_regions,table,keepouts. Regions have id,center_m,size_m; context can have normal and known_geometry=false (curtain). Keep uncertainty distinct; two direction labels alone do not establish metric extrinsics. Return a coarse proxy quickly; do not wait for detailed meshes. Region `kind` must match requested background include categories, or use a requested region ID. If not already metric/registered, `register_scene` merges the proxy and completed calibration after hand-eye.
2. **configure_control** (managed_scripts only): configure the selected controller/backend; write scripts/environment requirements and checksums. Return status=passed,script_hashes and optional robot_update. This task itself does not authorize movement. Respect a provided controller rather than silently switching computers. Scripts must reuse existing transport, avoid credentials and not reconnect automatically.
3. **preflight** (30s target, 60s maximum; reuse driver/URDF/frame evidence): actual device/controller state and model mapping, user camera preferences, reuse current/cached exposure and a few fresh images, clipping/brightness assessment; only test alternative exposure when current frames are visibly unsuitable and manual-setting readbacks. `autocollect.camera.evaluate_candidates` and validate_locked_settings can validate saved samples. Return camera_test_passed=true,exposure_locked=true,geometry_verified=true, camera_test_report={status:passed,...}, exact manual readback fields (exposure_us,gain,white_balance_k,auto_exposure=false,auto_white_balance=false), settings and optional camera_update/robot_update. camera_update can change only tested exposure/gain/white balance and manual-mode fields; selected settings are saved to effective_config.json before planning. If exposure changes, apply the selected value to the run's camera config before freezing plans; do not fabricate readback. For network failures check route/interface/neighbor/FCI status; request human actions when necessary.
4. **handeye** (180s maximum): validate or solve current hand-eye and usable view. Emit `{"type":"calibration_ready","usable_view":...,"scene":...,"robot_update":...}` as soon as the first valid, registered artifact is available; continue remaining hand-eye acquisition. Final result has status=passed,usable_view,calibration evidence, optional registered scene and robot_update. If scene inference is still pending, return calibration evidence without waiting; a later **register_scene** task receives scene+calibration and must return a metric scene with registered=true. Changed final dependencies invalidate speculative planning.
5. **prepare_execution**: independently inspect current plan/verifier, confirm current authorization and fresh actual robot state, check full actual-start connector with current geometry, preserve entry/exit telemetry. Return status=passed,plan_hash,actual_start_checked=true,entry_path_checked=true plus entry artifact paths. Never substitute a historical initial pose for a fresh state.
6. **capture**: follow approved synchronized joints using configured speed/acceleration/jerk. Stop/settle for clear images, use bounded async storage where supported. Save measured poses/settings/native RGBD in the run directory. Emit `{"type":"progress","committed":N,"expected":TOTAL,"view_id":"objects:000000"}` only after server commit. Emit `{"type":"motion","expected_seconds":S}` for a checked long transit (maximum heartbeat exemption65s). Keep heartbeats during motion. On physical errors emit evidence and complete with status=interrupted,error,committed. On success return status=completed,committed,plan_hash,parked_idle=true,final_state (fresh healthy Idle q/dq/current_errors) only after real parking/close verification.
7. **diagnose_resume**: audit saved prefix and pending reached-but-unphotographed pose; inspect current physical fault and fresh robot state. Return plan_hash,committed, prefix_audited,fresh_robot_idle,recovery_path_verified,dependencies_match,physical_issue_cleared booleans. A false/missing field prevents recovery. Never clear faults or relax geometry/guards to manufacture a pass. At most one checked resume; replay no completed motion or committed image.
8. **inspect_background**: after user clear confirmation, take fresh observations; update moved auxiliary/fixed items. Return status=passed,cleared=true,scene. The provisional background model removed target objects but does not prove actual clearing.

Usable view includes serial,stream,mount_hash,calibration_hash, established_during="handeye", intrinsics {width,height,fx,fy,ppx,ppy}, allowed_rect_xyxy, exclusion_polygons_px and margin_px. This artifact is stored inside both plans and included in their hashes.

robot_update may set adapter,geometry_root,initial_q,T_flange_camera,model_evidence,URDF/mesh/link/tool properties. It cannot silently change speed,acceleration,jerk,control-host or authorization preferences. Numerical adapters implement the contract documented in the repository's docs/ADAPTER.md; only pure model modules are imported. Real adapter source/assets and implementation hashes are checked again in the independent verifier.

## Capture layout and evidence

Save each phase separately under `payload.directory`:

- `scan/wrist/color/000000.png`, etc.; raw uint8 RGB and uint16 depth, no synthetic fixtures or hole filling.
- `scan/samples/000000.json`: index,plan_sha256 (=v3plan_hash),files with color.png/depth.png sha256, aligned_depth=false,robot_before/after,T_flange_color_camera,T_base_camera, timestamps, camera_settings, intrinsics/depth scale/extrinsics,quality flags.
- Robot snapshots: q,dq,robot_mode="RobotMode.Idle",current_errors="[]",O_T_EE,F_T_EE as column-major16 arrays,robot_time_s. Actual camera pose is measured O_T_EE × inv(F_T_EE) × hand-eye.
- `scan/segments/000000.json` for each verified command: command_index,plan_sha256,state_samples,final_state. Snapshots include q,q_d,dq,robot_mode,current_errors,all four contact/collision arrays. Audit checks target settlement,speed/tracking and the actual checked-line corridor.
- Execution telemetry, final parked state and source hashes stay alongside data; no credentials. A GUI progress bar is not audit evidence.

The built-in dataset auditor checks count,PNG decode/dtype/hash,measured camera transform,stationarity and per-session time ordering. The worker remains responsible for actual motion telemetry and physical stop evidence. Demo files are explicitly synthetic; never import them into a real run.

On GUI/service restart, do not auto-resume. Inspect persisted events,state,plans and committed files, confirm live transport/robot state, and use a new explicitly authorized recovery task. The current application does not restore a hardware executor merely by loading saved JSON.

## Live progress and deadlines

Every task event, including tasks without a stage callback, is persisted as worker_event and exposed in activities. Heartbeat age is computed separately from page polling and last business progress. GET /api/runs/{id} includes task health, capture_targets, completed_view_ids, planning preview counts, performance and last activity. GET /api/runs/{id}/plan/{phase} may return status=draft_not_executable before the final verified plan exists. Draft points never authorize motion. Closed tasks still accept heartbeat (cancel_requested=true) and late stop_ack evidence.

Stage timeouts cancel the task; lost physical state remains unknown until the handler reports feedback. Configure/preflight60s, scene/register60s, handeye180s, unclaimed task60s are defaults. The 1800s run target is reported as elapsed/budget_exceeded; it never silently drops images or turns off hardware protections. Existing plan review preferences are honored; already authorized runs may set require_plan_review=false, but clearance confirmation remains mandatory.
