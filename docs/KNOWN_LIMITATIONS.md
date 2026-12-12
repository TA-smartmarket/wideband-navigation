# Known limitations

- **BLOCKED physical feedback:** right shaft/encoder motion is not independently
  reconciled. The existing milk-route attempt failed. No new physical success.
- **FAIL disturbed clearance:** seed91 wheel disturbance exhausts footprint
  clearance on node11 route. Commands stop; disturbed arrival is not a pass.
- **Model:** synthetic quantized encoders, lag and wheel mismatch do not establish
  actual torque, slip, battery, caster, missed-step or magnetic-field behavior.
- **Mode differences:** legacy14 UWB cases use path follower, not distance executor.
  They meet behavioral expectations; quality08 FAIL,06/07/09/10 WARNING. Their
  arrival radii do not establish the .05 m ideal target.
- **UWB:** real clock/frame/offset integration and full UWB+encoder floor route
  unverified. A single tag cannot establish initial yaw.
- **Config/geometry:** measurement flags remain false for important dimensions.
  NVS/private flags may differ from JSON. Rates have compile-time counterparts.
- **Diagnostics:** stop reasons exist, but the full requested per-event command-age,
  previous-state, source, sensor/communication/watchdog snapshot is incomplete.
- **Electrical/timing:** independent physical stop, enable polarity, brownout/noise,
  sustained task timing, ISR waveform and power-cut persistence need bench evidence.
- **UI:** script regressions ran; no new interactive Three.js/multi-device visual test.
- **Planner concurrency:** shared Dijkstra scratch requires serialized callers;
  dashboard uses a common lock. General concurrent foreign clients are not certified.

No faults, tolerances, footprints or obstacles were relaxed to obtain test passes.
Software compilation is not hardware/production readiness.
