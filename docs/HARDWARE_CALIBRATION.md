# Hardware calibration and bring-up

On 9 December 2026, physical validation remains BLOCKED by right feedback
uncertainty and required operator authorization for motion. No new upload,
motor motion or NVS write occurred. Use the existing
[calibration controls](CALIBRATION_GUIDE.md), not a new calibration tool.

## Read-only preparation

Inspect config.get, CMD:status, CMD:route, boot ID, firmware hash/map signature,
fresh wheel/UWB packets and encoder/watchdog/NVS capability flags. Verify the
effective settings rather than inferring them from a compiled profile. Confirm
motor/encoder channel identity against pin_config.hpp, physical geometry,
driver current/microstep DIP settings, supply and stop mechanism.

For passive recording, first stop any mission and arrange exclusive port ownership.
Opening pyserial may reset ESP through USB-UART DTR/RTS. Do not disconnect an
active dashboard to record. Replace COM9/session name as needed:

```powershell
python scripts/capture_hardware_log.py --port COM9 --baud 115200 --label right_encoder_static
python scripts/audit_hardware_log.py hardware_logs/<recorded_session>
```

## Resolve right feedback before powered motion

With physical supervision, independently disable drive, engage and confirm
E-stop, and verify zero STEP growth. Start timestamped recording before touching
the shaft. Mark wheel and magnet; use video or an external angle reference.
Turn a known quarter-turn, return, then a complete turn; repeat each side.
The previous verbal turn report and recorded window were inconsistent.

At direct 1:1 coupling, expect approximately 1024/4096 signed counts per
quarter/full turn; raw angle wraps 4095↔0. Compare local sign/monotonic changes,
magnet status, sample timing and accumulation. If raw stays fixed during a
synchronized visible turn, investigate channel identity, coupling and sensor
field/alignment. Do not turn invalid feedback into a calibration multiplier.
An ambiguous sample gap requires explicit stopped zero/reinitialization and
restoring the known physical pose.

## Powered stages: explicit authorization for each stage

1. Wheels lifted: use existing calibration ARM/MOVE controls and heartbeat at
   .005–.03 m/s. Test one wheel forward/reverse, then the other. Confirm shaft
   direction against feedback. Stop immediately for opposite feedback, abnormal
   sound/current, stale data, fault or reboot. Never clear/retry automatically.
2. Verify quarter/full/multiple wheel revolutions and commanded pulses versus
   independent physical rotation. One nominal turn travels .398982 m.
3. Clear measured floor: .5, 1 and 2 m forward/reverse, independently measured
   distance and heading drift; target ≤5% distance error.
4. External angular reference: CW/CCW45°,90°,180°,360°; target90° error≤5°.
   Effective track needs an independent body angle, not encoder yaw.
5. Single waypoint, turn, multiple waypoints, mode transitions and stop/recovery.
   Then place axle at node1(.9,1.2), yaw0(+X), initialize/confirm reset counter,
   select milk dynamically, inspect route1→2→6→10 /6 m, ARM then START.
   Repeat for all reachable products and several trials; physical final error≤.15 m.

Nominal mathematical checks, not measured calibration:
circumference π×.127=.398982 m; at .5 m/s,75.19 RPM and4010.20 pulses/s.
At .42 m track,90° spin needs ±.329867 m wheel travel,2645.67 pulses and
3386.46 encoder counts per wheel. Encoder and motor resolutions differ.

Record external trajectory, UWB, odometry, encoder distance, STEP, heading,
cross-track/arrival error, duration, stops and power observations. Test under load
only after low-speed stability; increase toward .5 m/s only after repeated passes.
Save justified geometry/PID explicitly, read back, reboot safely and verify NVS.
All new physical accuracy claims remain NOT VERIFIED until these measurements exist.
