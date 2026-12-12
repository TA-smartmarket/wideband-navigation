# Bench after operator rewiring — 9 December 2026

The operator reported rewiring to the supplied diagrams and explicitly confirmed
raised drive wheels, supervision and accessible power stop. This creates a new
physical wiring condition; earlier motor-pairing conclusions are historical.

Firmware now matches the declared diagram: left STEP/DIR/ENABLE4/5/6, right7/15/16;
left encoder SDA/SCL17/18, right8/9. Motor assignments remain centralized in
pin_config.hpp. Both motor DIR inversion settings are false; left encoder
inversion remains true, right false. No PID gains or fault limits were changed.
I2C remains at the existing tested100kHz rather than changing to the diagram's
provisional400kHz during diagnosis. README and the wiring table match this epoch.

## Build and deployment

The prior attempted motor-pairing upload failed with chip stopped responding;
it must not be counted as a successful deployment. After the wiring update,
normal-profile build/upload succeeded with esptool hash verification. Configuration,
image hash, UTF-8 build/upload logs and snapshots are preserved in
`hardware_logs/rewired_bench_20261209_164934/`.

The connected firmware reported encoders/watchdog enabled, NVS disabled and
healthy acquisition. Native regressions passed146/146; both firmware host
harnesses passed. The manual-control harness now includes a ten-second .5m/s
synthetic-feedback test. Simulator route regressions and14 JavaScript tests
also passed. Host evidence does not establish actual physical behavior.

## Physical outputs and observed feedback

| Test | Result |
|---|---|
| Isolated left .02m/s,1.3s bound | Only left moved in feedback: +204counts; left228STEP, right0 |
| Isolated right .02m/s,1.3s bound | Only right moved in feedback: +243counts; right199STEP, left0 |
| Both .05m/s, requested4s | Guard stopped after about .9s of heartbeat span: reverse left feedback |

The .05m/s run had positive target7.519RPM on both sides. Left feedback changed
from-1.238 to-7.627RPM; right followed at8.079 then7.577RPM. Left count delta
was-308 for416 emitted pulses; right+456 for359 pulses. Left raw values changed
498→505→681→806 while recorded targets and outputs remained positive.
In the earlier low-speed left jog, raw had moved703→646→549→498. This is a
local raw-direction reversal away from the0/4095 boundary. A global sign change
alone cannot establish a correct full-revolution transfer.

Both tests finished with E-stop active and motor outputs zero. The bounded
guard did not raise tracking limits, replace encoder samples or force a pass.
This evidence establishes motor/encoder channel pairing for the rewired rig;
physical forward orientation and full-turn encoder transfer still need external
observation. It does not determine whether the left rotor actually reversed,
oscillated or produced a non-monotonic magnetic reading.

## Manual timeout investigation

Recent user-manual logs contain left/right_tracking faults and separate manual
heartbeat timeouts. Before rewiring, isolated jogs proved crossed motor/encoder
feedback; the diagram wiring and matching firmware remove that specific pairing
error. The new .05m/s failure establishes that this is not yet a complete manual
control repair.

A browser timing probe ran in a hidden Chrome page: its100ms timer fired roughly
once per second, exceeding the350ms heartbeat deadline. That demonstrates why a
hidden page cannot maintain manual drive. Existing blur/visibility safety stops
remain appropriate. It does not prove that background throttling caused every
reported stop, or verify foreground heartbeat performance. No browser-driven
powered test or relaxed heartbeat timeout was used.

## Pending independent measurement

A stopped left-wheel full-turn recording was started, with instructions to
disable driver power and manually turn the marked wheel once forward. A true
1:1 turn should be compared with4096 counts and its complete raw-angle sequence.
This tests sensor transfer without commanded motor torque; the operator's
completion and recorded trace must be correlated before diagnosing a component.

Physical .5m/s operation, independent floor-distance accuracy and autonomous
floor navigation remain NOT VERIFIED/NOT TESTED. They were not attempted after
the guarded low-speed failure. Do not describe raised-wheel odometry as actual
floor movement or a successful autonomous route.

## Operator full-turn reply and continuous-log recovery

The operator reported completion after the dedicated ten-minute recording had
expired. That recording contained stationary data only and cannot be presented
as the requested turn. The dashboard's continuous hardware log remained active
on the same boot and captured movement at uptime2221021–2222021ms.

During this later event, firmware RIGHT gained3355 counts and firmware LEFT
stayed approximately stationary. Both outputs and STEP deltas were zero, and
encoder health remained true. The active channel's raw angle did not return
to its starting value, so this is not a verified4096-count complete revolution.
The operator's description of turning the left physical wheel conflicts with
the firmware channel that moved; wiring/side identity must be reconciled before
assigning a direction correction or calibration factor. It does not establish
sensor damage. The exact window/raw sequence is saved in the bench session's
operator_full_turn_continuous_log_summary.json.
