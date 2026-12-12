# Continuous motion investigation — 12 December 2026

## Observed stop

Live `/api/state` matched the operator screenshot: route 1→2→6→10→11→12,
segment 10→11, pose (3.7633, 4.7759, -0.00418 rad), execution error
`static footprint collision`, automatic fault stop, zero motor targets.
The device commissioning cap was 0.1 m/s; 0.5 m/s was only the upper limit.
Evidence snapshot: `hardware_logs/current_state_review.json`.

The configured rack ends at y=4.5 m. At nominal y=4.8, a 0.49 m wide
trolley plus 0.03 m margin leaves only 0.025 m extra clearance. The recorded
2.41 cm lateral deviation and small heading error consume that clearance.
A regression test reproduces the collision at the recorded pose.
The operator confirmed that rack positions/dimensions are illustrative and
have not been measured. This is a virtual-map conflict, not proof of a physical impact.

## Implemented candidate

The shared C++ MotionExecutor supports optional continuous motion. Straight
legs are joined by tangent quadratic curves; nodes on straight legs have no
stop, and blended corners have no settling dwell. Initial heading alignment
and the final destination still stop. Heading PID corrects the trajectory
heading and lateral displacement; curvature supplies the nominal turn rate.
Speed is limited by wheel speed, yaw rate and curve acceleration, with backward
braking before bends and the destination. Linear/angular slew limits remain.
Full footprint samples include a tracking reserve; blocked curves are rejected
before motion. The runtime collision, stale feedback, pause and E-stop checks remain.
U-turns and trajectories exceeding the bounded sample storage are rejected.

Candidate JSON fields inside `execution`:

```json
{
  "continuous_motion": true,
  "commissioning_speed_mps": 0.5,
  "corner_blend_m": 0.35,
  "tracking_reserve_m": 0.05
}
```

These settings are now active in the repository configuration. Do not claim
0.5 m/s physical operation from the ideal model. Wheel PID gains
have not been retuned without a supervised physical speed measurement.
The current illustrative rack scene is intentionally rejected by the continuous
planner: silently shrinking racks or disabling collision checking would hide
the underlying map mismatch. Measure/correct the scene before activation.

The dashboard now displays the executor's specific fault instead of only
`navigation_error`; planning failures preserve the specific executor reason.

## Evidence

- Native suite: 152 tests passed; subsequent additional continuous pause/stale/
  E-stop test passed with the complete 16-test motion executor suite.
- Ideal differential-drive integration: route to node 12 reaches destination
  within 4 cm, reaches 0.5 m/s on straights, passes all four intermediate
  segment transitions above 0.05 m/s, and respects command slew limits.
- Original narrow scene rejected before start; recorded collision reproduced.
- Dashboard JavaScript controls: 14 tests passed.
- Configuration validation and native shared-library rebuild passed.
- Dashboard Python suite: 53 tests passed.
- ESP32-S3 firmware build passed (RAM 167680/327680 bytes). Not uploaded.

Not yet verified: physical 0.5 m/s tracking, wheel PID tuning, measured map,
physical continuous turns. Browser MCP still reports pairing-needed.

## Subsequent map synchronization

The operator edited all three rack lengths from 3.0 to 2.5 m in the dashboard.
ARM was correctly rejected because the firmware still had the old scene.
Saved the current dashboard scene using `/api/navigation/scene`, validated it,
rebuilt and uploaded firmware on COM9. Upload and flash hash verification passed.
After reconnect, both host and device report map signature **761391573**
(old device signature 2006176079). Encoder feedback healthy, fault_stop false,
both targets zero, IDLE. Restored runtime position source to encoder odometry.
Pose initialization is required after reboot; no physical pose was invented,
ARM/START was not sent, and no movement was commanded. Continuous mode remains
off and commissioning cap remains 0.1 m/s. Historical collision tests now
construct the original rack dimensions explicitly so map edits cannot erase
the regression fixture; all 16 executor tests passed with the new active map.
