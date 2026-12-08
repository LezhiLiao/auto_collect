# AutoCollect v3

Read README.md, config.example.yaml and skills/collect-real2sim/SKILL.md. The user/options config compiles into the existing runtime schema; keep old runtime configs compatible. Put reusable stage instructions under the repository-owned skill, not live site-specific scripts.

Tests, GUI verification, code changes and publishing never command hardware. Demo is synthetic. Real execution requires the existing authorized device plugin, current calibrated scene and independent path verification. Use one persistent SSH transport per server/device, never reconnect automatically. Data and large artifacts stay on the server, local buffers in RAM. Never commit credentials, device addresses, captures, live approvals, meshes or weights.

Fast startup: reuse supplied controller driver, URDF/SDK, coordinate conventions, confirmed limits and installation. No profile cache is not a reason to rebuild an adapter. Read current state once and sample a few camera frames; only observed mismatches justify deeper work. Target30s/max60s; no extra robot movement for repeated validation. Do not repeat permissions already granted; a stop revokes further motion.

Foreground default50/30/20 standard/low/extreme views with per-object azimuth checks; all are part of the original image budget. Preserve5/15/25cm gripper-to-object-top layers. Background60/40 focus/context honors configured region scope. Planning target60s/max120s,1.5cm position/10deg orientation tolerances; retain valid swept-path/controller checks and bounded local repair. Publish drafts early, execute only complete verified plans in this release.

Scene inference overlaps hand-eye; background planning overlaps foreground capture. Device tasks serialize in the persistent worker. Use the single runtime event/snapshot source for GUI. Heartbeat loss is not proof of stopped hardware; preserve physical error evidence, honor cancellation, and never blind-retry an unknown motion result. End with parked-state/data audit; no automatic reconstruction training. Thirty-minute completion is a target requiring hardware measurement, not a demo-derived claim.
