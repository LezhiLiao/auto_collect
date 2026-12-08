## Persistent SSH rule — user requirement

For the TwinAligner intranet server, keep ONE persistent SSH transport and reuse it throughout the task. Repeated new SSH connections can trigger an intranet ban that is difficult to remove. Never retry a failed connection automatically, loop reconnects, or create a fresh ssh/scp/rsync connection per command or frame. Use the already-open interactive SSH session; file transfers may reuse its existing ControlMaster socket only if fallback to a new connection is disabled. If the session drops, stop remote operations and report it; obtain user direction before reconnecting. This applies to generated scripts and capture uploaders too. Store capture data and large artifacts on the server, with local temporary buffers in RAM.

## Repository boundaries

This is the standalone private auto_collect project. Never change visibility to public or publish under TwinAligner unless explicitly requested. Keep raw captures, model checkpoints, credentials and environment copies outside Git. Preserve the distinction between global photo, fixed overview and wrist streams. Treat historical experimental scripts as environment-dependent code, not current live robot authorization. Tests and publishing must not command hardware. The diagram's feedback loop is proposed, not deployed. Read docs/INPUTS.md and docs/EXPERIMENTS.md before adapting the pipeline.

## Current v2 workflow

Use v2/WORKFLOW.md and v2/config.example.yaml. Inputs are two directed global photos plus config; registration precedes separately user-confirmed object and cleared-background capture. Current background budget is 300 views with overlap retained. The completed physical test recorded 452 object and 300 background views per camera. Use clearance_mm: 40 and the bounded motion/cable policy documented in v2/WORKFLOW.md. v2/full_process_test/source is an environment-dependent source archive: never import its hardware modules for tests. Offline plans and historical executors do not imply live authorization. Updates to documentation, skills and publishing must not command hardware.


## Maintained v3 workflow

For current pipeline development use v3/README.md, v3/AGENTS.md and v3/skills/collect-real2sim/SKILL.md. Foreground coverage defaults50/30/20 standard/low/extreme with actual-pose and azimuth checks, preserving5/15/25cm gripper gaps; background60/40 honors configured region scope. Startup target30s,max60s; planning target60s,max120s. Reuse supplied drivers/URDF/frames and existing evidence rather than researching them on each run. User/options config compiles to the legacy runtime schema; stage skills and persistent worker are in v3. Keep sequential hardware phases while overlapping dependency-ready numerical planning. GUI and tests must never command hardware; real mode requires current agent/backend evidence. Preserve v2 provenance and all existing datasets.
