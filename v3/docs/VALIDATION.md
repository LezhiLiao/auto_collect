# v3 standard workflow validation

Offline suite: 26 tests, 25 passed, 1 optional URDF dependency test skipped in the available environment. Coverage includes backward-compatible configs, six-object angle/azimuth quotas, background selection/bounds, trajectory tampering, queue deadline cancellation, stale/lost heartbeat, worker device serialization with concurrent scene work, bridge-loss cancellation, HTTP events and late stop acknowledgments.

Browser: Chrome headless, complete DEMO workflow, 300/300 foreground + 300/300 background, no JavaScript exceptions. Both plans were available at foreground clearance. Completed trajectory points were rendered from 300 committed view IDs. The page exposed worker health and elapsed/target time. JavaScript syntax and seven skill manifests/relative links were validated.

No robot, camera, controller SDK or hardware worker was started. DEMO frames are synthetic. This validation does not establish real device support or the 30-minute physical throughput target. Streaming execution of verified partial batches is not implemented; early displayed points remain non-executable drafts. Real dual-arm execution requires the corresponding device/numerical adapter.
