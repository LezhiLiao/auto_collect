
## Persistent SSH rule — user requirement

For the TwinAligner intranet server, keep ONE persistent SSH transport and reuse it throughout the task. Repeated new SSH connections can trigger an intranet ban that is difficult to remove. Never retry a failed connection automatically, loop reconnects, or create a fresh ssh/scp/rsync connection per command or frame. Use the already-open interactive SSH session; file transfers may reuse its existing ControlMaster socket only if fallback to a new connection is disabled. If the session drops, stop remote operations and report it; obtain user direction before reconnecting. This applies to generated scripts and capture uploaders too. Store capture data and large artifacts on the server, with local temporary buffers in RAM.

## Repository boundaries

This is the standalone private auto_collect project. Never change visibility to public or publish under TwinAligner unless explicitly requested. Keep raw captures, model checkpoints, credentials and environment copies outside Git. Preserve the distinction between global photo, fixed overview and wrist streams. Treat historical experimental scripts as environment-dependent code, not current live robot authorization. Tests and publishing must not command hardware. The diagram's feedback loop is proposed, not deployed. Read docs/INPUTS.md and docs/EXPERIMENTS.md before adapting the pipeline.
