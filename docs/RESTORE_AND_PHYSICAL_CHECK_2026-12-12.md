# Restore and physical direction check ? 2026-12-12

Git reflog established that checkout moved from audit/full-system-2026-12-09 (1b6dede) to older main (7eb1f6b). This explains the lost ARM/distance-executor UI and reverted control configuration. Runtime, config, shared core, simulator, tests, scripts, and associated docs were restored from the audit branch without changing branch or resetting unrelated report work. Previous local edits were archived under hardware_logs/restore_audit_20261212/before_restore.zip and before_restore.diff. Current AGENTS.md was preserved.

Restored screenshot-style ARM/navigation panel and reset button. Default 3D camera now faces the floor nearly from above with X horizontal, matching the supplied reference orientation. Added new asset version and HTML revalidation. Visual browser verification is still blocked: Browser MCP returns pairing-needed despite operator reporting a pairing attempt.

149 native tests, 53 dashboard Python tests, 14 dashboard control tests, firmware manual-control and AS5600 host harnesses pass. Firmware built and uploaded on COM9. Readback confirms track 0.42 m, wheel PID 0.1/0/0, commissioning speed 0.1 m/s, maximum linear speed 0.5 m/s, restored motor and encoder channel mappings.

Operator confirmed node 1 facing node 2, clear route and supervision. A bounded 1.2 s manual pulse at 0.08 m/s was issued and stopped. Odometry reported x=0.9891, y=1.1994 from x=0.9, y=1.2, heading=-0.03015; no tracking fault or encoder failure. Operator explicitly reported physical direction/movement NOT corresponding. Therefore this is a failed physical direction verification, not a successful route or calibrated result. Further motion and PID selection await precise actual direction. No node-to-node route was run.

Evidence: hardware_logs/restore_audit_20261212/short_motion.json, device_restored.json, summary.json, build.txt, upload.txt, native.txt.
