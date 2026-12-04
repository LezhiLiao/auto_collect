# AutoCollect v3

Read README.md, config.example.yaml and docs/AGENT_PROTOCOL.md. This is the maintained v3 code; historical v2 scripts are evidence, not a universal executable backend.

Tests, GUI deployment, code changes and publication must never command hardware. Demo mode is synthetic and must remain visibly labeled. A real job needs current scene registration, controller/frame/URDF matching, measured usable camera view, locked tested camera settings, phase-bound user authorization, independent final path verification and fresh actual-start/parking checks.

Use one existing persistent transport per device/server; never reconnect automatically or open SSH per command/frame. Data and artifacts stay server-side; local buffers bounded in RAM. Never commit credentials, captured images, device addresses, live approvals, third-party meshes, model weights or runtime event logs. The GUI never creates SSH itself; the attached agent owns device orchestration.

Follow current user authorization; do not repeat a plan confirmation the user has explicitly supplied or supersede a stop. Verify full paths, retain physical error reports and require operator inspection for cable tension/contact; never auto-clear robot faults or weaken hardware protections. The speed ceiling is0.7rad/s, with independently verified acceleration/jerk. Use the configurable5/15/25cm lowest-gripper-to-object-top layers,60/40 background allocation, calibrated usable pixels and fast bounded local repairs. Overlap planning only after its dependencies become valid; execution stages remain sequential.
