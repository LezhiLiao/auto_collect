# Capture contract

`objects/` and `background/` are different static scenes. Each contains `scan/wrist`, `scan/fixed`, `scan/states.jsonl`, `scan/summary.json`, `trajectory.json`, and (for the preflighted runner) `planned_trajectory.json`.

All distances are metres. Depth PNG is uint16 optical-axis Z, with `units_m` in camera metadata. Color and depth in the simulation are aligned. Image IDs map directly to `stop` in states. `T_base_camera` maps OpenCV optical camera coordinates into the robot base frame. The new COLMAP exporter inverts it into world-to-camera and uses quaternion order wxyz.

The simulation's six-vector `tcp_base_m_rad` is a legacy-compatible field name for the **wrist_3_link control frame**, not the real controller's configured TCP. Its first three entries are position; the last three are a rotation vector in radians. Use the explicit `T_base_camera` for reconstruction. Real-driver integration must explicitly convert its actual TCP to the configured control frame and preserve the correct hand-eye transform.

Pilot sessions created before the clock fix had a looping Isaac timeline. `normalize_pilot_clock.py` preserves those values as `timeline_time_ns` and labels `clock_domain=looping_simulation_timeline`; it does not manufacture monotonic timestamps or exposure windows. For these pilots, image/pose correspondence is by stationary capture index. Their trajectory timestamps cannot support velocity or hardware synchronization claims. The updated runner records host monotonic acquisition timestamps, which still are not sensor exposure timestamps.

`meta.json` records the synthetic camera calibration. `T_parent_camera` is relative to the frame in `parent_frame`. The fixed camera is relative to `robot_base`; the wrist camera is relative to `wrist_3_link`.

The existing `demo/auto_recons/import_stop_scans.py` expects real exposure windows and non-null measured TCP speeds. The pilot does not impersonate that contract. `scripts/export_colmap.py` supplies metric camera poses, RGB/depth links and `dataset.json` without passing through the hardware importer. It exports no sparse points; initialize from depth or triangulate before training a Gaussian asset. The old `build_base_scene.py` hardcodes other calibration transforms and must not be run unchanged on this dataset.

Planning report collision decisions use sampled arm centreline envelopes, a tool sphere, a table plane and object AABBs. They are neither full mesh collision checks nor an exhaustive search over IK branches. Background collision geometry, cables, exact gripper shape and interpolated sweep guarantees remain open. This dataset is a simulation pilot; `real_execution_ready` remains false.
