# Bug fix report — 9 December 2026

| Changed file | Reason |
|---|---|
| simulator/smart_trolley_sim/simulation.py | Generate calibrated sensor-space raw counts with configured sign/ratio/resolution |
| simulator/test_navigation.py | 18 baseline runs and a separate disturbed-clearance safety regression |
| README.md | Align current channels, .42 m track, .50 m/s ceiling and stop description |
| docs/data_contract.md | Separate protective fault acknowledgement from operator E-stop reset |
| docs/TEST_RESULTS.md and audit deliverables | Preserve evidence, limitations and operator procedure |

Caller chain inspected before editing: SimulationEngine.step →
NavigationCore.submit_encoders → nav_submit_encoders → WheelEncoderTracker →
DifferentialOdometry → MotionExecutor. Dashboard and CLI --encoder consume
this engine. Legacy UWB scenarios use the other existing execution mode.

Before: 3/50 dashboard failures despite 146 native passes. After: 50 dashboard
passes and 18 new baseline route runs pass. The separate protective-stop test
does not count as successful disturbed-route arrival.

No C ABI, schema, exports, fixture format, dependency, JSON setting, GPIO,
controller gain or safety threshold changed. Existing user work was preserved.
No physical before/after success is claimed. See [root causes](ROOT_CAUSE_ANALYSIS.md)
and [test results](TEST_RESULTS.md).
