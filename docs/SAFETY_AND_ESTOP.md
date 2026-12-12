# Stop behavior — 9 December 2026

| Trigger | Result | Recovery |
|---|---|---|
| Operator E-stop | Driver stopped; separate E-stop latch | Explicit reset, which must not resume movement |
| Encoder/tracking/deadline fault | Driver stopped; FAULT_STOP/fault_reason | Inspect cause, healthy feedback, neutral/STOP acknowledgement, fresh command |
| Autonomous position invalid | Protective fault stop | Restore sensors, acknowledge, new ARM/START |
| Manual heartbeat >350 ms | Manual target stopped; watchdog event | Fresh intentional manual input |
| STOP/CANCEL | Motion stopped, pending manual/execution work discarded | New explicit command |
| Arrival | Settled ARRIVED, zero command | New mission |

The wheel/driver safety gate overrides targets. WheelControlSystem serializes
E-stop with final writes; clearEmergencyStop zeros targets and resets the
reference. It does not execute a stored route. Automatic faults remain distinct
from explicit operator E-stop.

The existing host harness reproduces opposite right feedback, right_tracking,
reset while feedback remains incorrect, recovery after correction, reversals,
stale/invalid feedback, deadlines and calibration faults. It uses GPIO/I2C stubs.
JavaScript tests distinguish protective faults and require device-confirmed ARM.
These are not physical stopping-distance evidence.

Earlier right_tracking logs show EMERGENCY_STOP under the older policy.
They indicate target/feedback disagreement, not proof of a switch or heartbeat
trigger. Current MQTT rejects retained motor commands; dashboard publishes
without retain. Long-duration real-broker validation remains unverified.

Wheel telemetry exposes fault_reason/fault_stop, health, target/actual RPM and
timing. Executor errors and watchdog events add context. The complete requested
per-stop snapshot of trigger, previous state, last command/age, sensor and
communication/watchdog state is still incomplete; streams require correlation.

No physical E-stop GPIO or independent electrical stop path was verified here.
Enable polarity, noise, power/brownout, actual stopping distance, pulse waveform
and sustained scheduling require physical measurements. Preserve all protection
while resolving the right feedback evidence.
