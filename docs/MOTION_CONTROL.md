# Motion control implementation

Operator-only E-stop policy (2026-12-09): firmware build/upload passed,
host wheel-control regressions cover tracking, encoder, deadline and calibration
FAULT_STOP without E-stop, and explicit operator E-stop remains latched.
14 JavaScript tests and 12 dashboard safety tests passed. A bounded physical
manual run is recorded at `hardware_logs/operator_estop_20261209_140906/`;
it finished IDLE with zero output and unchanged boot ID. No automatic fault
occurred in that short physical run; fault-path verification is host-tested.

Navigation remains the shared C++ Dijkstra / path follower / heading PID chain.
The existing wheel velocity PID and hardware-timer STEP/DIR service remain the
actuator path. No blocking pulse loop was added.

Wheel PID references also use the shared `StepperAxis` acceleration/reversal
profile, so tracking checks compare measured speed with an attainable target.
Calibration retains its own distance-bounded reference. Latched wheel faults
remain in telemetry `fault_reason` until acknowledged with neutral manual input,
STOP, or a new ARM. E-stop is reserved for explicit operator commands. See
[the manual-control audit](AUDIT_MANUAL_2026-12-08.md) for regression evidence
and explicit recovery after an ambiguous encoder gap.

`CalibrationMotion` is a separate bounded commissioning mode in the shared core.
Its states are DISARMED, ARMED, DRIVING, SETTLING, COMPLETE, FAULT and
EMERGENCY_STOP. The navigation FSM retains its existing states; the two systems
do not both own actuator commands. Starting navigation or manual control cancels
commissioning ownership. Stop/E-stop cancel it, and E-stop must be explicitly reset.

`calibration.arm` requires explicit confirmation, enabled encoder feedback,
watchdog, healthy fresh sensors, zero targets and nearly stopped wheels.
`calibration.move` accepts signed left/right wheel distances within +/-3 m and
speed .005–.15 m/s. Firmware ramps are .30 m/s². Position error sets a braking
speed bound sqrt(2 d abs(error)); the longer wheel move defines the synchronized
speed and acceleration ratios. The existing wheel velocity loop follows those
targets. Calibration additionally bounds corrected output to .15 m/s and at
most .02 m/s above target, without reversing target direction. This is encoder wheel-position control; its result is not an externally
verified chassis angle.

Completion requires both position errors within .001 m and both measured speeds
below .005 m/s for 300 ms. Heartbeats expire after 350 ms; a move expires after
120 s; absence of measured progress for 1.5 s faults. Travel outside the commanded
start/goal interval by more than .01 m faults, including wrong encoder direction. Invalid feedback, missed
control deadlines, existing wheel tracking faults or calibration faults remove
STEP output and latch a separate FAULT_STOP, without engaging the operator's
E-stop. A disconnected browser cannot maintain a test. After inspecting the
cause, release manual control to zero or send STOP; this acknowledges a fault
only with healthy feedback and does not start motion. A new ARM acknowledges
the fault before autonomous navigation is armed. E-stop is engaged only by
an explicit operator command and requires RESET E-STOP.

The firmware wheel task owns geometry application, encoder sampling, PID and
odometry. Commands and config snapshots use the existing critical-section
mechanism. Geometry changes are rejected while targets/movement are active.
The dashboard uses NDJSON over the existing serial/MQTT bridges; stale queued
serial calibration commands expire. No automatic tuning or startup motion exists.

The ideal calibration simulator calls the same `CalibrationMotion`, at 100 Hz,
with an ideal wheel plant. It deliberately does not model slip, caster friction,
motor torque, current limits or supply sag. The Pygame simulator retains its
separate plant and fault scenarios around the same navigation core.
