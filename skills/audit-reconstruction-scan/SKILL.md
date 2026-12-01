---
name: audit-reconstruction-scan
description: Audit wrist-camera reconstruction scan data for frame integrity, image quality, pose synchronization and object/background coverage, without automatically executing a rescan.
---

**Persistent transport requirement:** read `../../AGENTS.md` before server access. Reuse one existing interactive SSH connection; multiplex only with new-connection fallback disabled. Never reconnect automatically or spawn a fresh transport per command/frame. If it drops, stop remote work and obtain user direction before reconnecting. Use `../../scripts/ssh_session.py` and `../../hardware/remote_storage.py`.

Read `../../docs/INPUTS.md` for required stage inputs, `../../docs/REAL_CAPTURE.md` for real RGB-D semantics, and `../../docs/EXPERIMENTS.md` for the actual scripts and external dependencies.


Read `../../DATA_CONTRACT.md` for simulation pilots and `../../docs/REAL_CAPTURE.md` for hardware captures; do not conflate the two.

Inspect each capture session independently; object-filled and cleared-background scenes must not be merged as one static scene. Distinguish planned coverage, reachable coverage and measured visible coverage.

- Check RGB/depth counts, readable files, dimensions, depth units and RGB-depth alignment, intrinsics/distortion, transform conventions, calibration source and frame indices.
- For real capture, verify image exposure windows fall within the measured stationary window, using before/after joint and control poses. Simulation timestamps and ground-truth poses must remain labelled synthetic; do not fabricate hardware timing evidence.
- Report sharpness, saturated/dark pixel fractions, valid depth, object pixel area and robot/gripper occlusion. Global sharpness and brightness alone do not establish target quality. Sensor-specific thresholds require calibration.
- For each object, count distinct usable viewing directions/elevations and report missing reachable surface regions; repeated nearby frames do not establish complete coverage. Table-contact undersides are excluded in The current workflow.
- For background, evaluate task-workspace surfaces and the base box at useful resolution; ignore distant curtain only when outside expected task views.
- For references, report board corner detection and calibration residuals/conditioning, color-card clipping, and mirror-sphere clipped highlights. An absent reference is “not evaluated”, never a pass. HDR reference exposures remain separate from regular reconstruction images.
- Inspect rendered previews. Output evidence, failures and unresolved checks. The current workflow produces a report and suggested future views only, with no feedback-driven robot motion.

Legacy integration target: session/trajectory.json and session/scan/{states.jsonl,summary.json,wrist/{color,depth,index.csv,meta.json},fixed/{...}}. The legacy importer resides in the external TwinAligner control/reconstruction workspace, not this standalone repository. Compatibility requires its actual exposure-window/state contract; a similar folder structure alone does not establish compatibility.

For the current two-phase approval and output layout, read ../../v2/WORKFLOW.md and ../../v2/OUTPUT_CONTRACT.md. Audit the configured background scope, including peripheral directions when requested; do not call unknown box backs or hidden surfaces covered.
