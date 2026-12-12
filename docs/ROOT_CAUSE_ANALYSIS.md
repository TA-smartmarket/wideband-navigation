# Root cause analysis — 9 December 2026

## RC1: simulated encoder direction and scale — RESOLVED

**File/function:** simulator/smart_trolley_sim/simulation.py,
SimulationEngine.step, encoder branch.

**Reproduce:** run dashboard unittest discovery on the pre-fix working tree.
Three of 50 tests failed: product arrival, next mission retaining pose/travel,
and mid-segment stop. A product run faulted at 2120 ms with
`moving heading exceeded`; another exceeded the route corridor.

**Cause:** raw generation always used positive wheel travel ×4096/circumference.
nav_submit_encoders correctly applied the configured tracker, including left
inversion. Forward physical left travel therefore became reverse estimated travel.
Dijkstra did not cause these failures.

**Correction:** generate raw sensor-space samples from each side's merged common/
specific direction, ratio and resolution. Shared C++ tracking still calibrates
the samples exactly once. Motor DIR inversion does not belong in this conversion.

**Verification:** all 50 dashboard tests pass. New simulator.test_navigation
covers both products, three headings and three sensor variants: 18 baseline
runs arrive within .05 m ground-truth error, maintain odometry agreement within
.01 m, and stop commands. Variants include both signs, 2048/4096 resolution and
2:1 ratio. These are synthetic measurements, not physical encoder tests.

## RC2: right feedback disagrees with forward motion — BLOCKED

**Boundary:** physical shaft/magnet/sensor/drive path; as5600_encoder.cpp,
wheel_control.cpp, shared tracker/odometry and executor.

**Evidence:** existing hardware_logs/milk_route_20261209_141318/result.json and
wheel_evidence.csv, physical_motion_check_20261209_141553/trace.jsonl,
measured_wheel_turn_20261209_141713/window_analysis.json, and manual-lock audit.
Milk route 1→2→6→10 /6 m failed with moving heading exceeded at about .095 m
encoder-reported progress; that is not independent floor travel. Right raw
feedback changes direction under forward commands in the manual evidence.
Older right_tracking stops follow persistent target/feedback disagreement.

The claimed manual one-turn window contains 140 samples with right raw=1194,
count=687 and unchanged STEP. That conflicts with the turn report and needs a
synchronized repeat; it does not prove a broken encoder.

**Confirmed:** the loop received inconsistent right motion feedback.
**NOT VERIFIED:** whether coupling, field/alignment, channel identity, sensor or
actual shaft/drive behavior causes it. I2C/magnet health cannot identify that.
Do not tune gains, reverse polarity or increase fault limits to hide it.
Verification requires [independent shaft measurement](HARDWARE_CALIBRATION.md).

### Operator counter-evidence: standalone dual-AS5600 sketch

After the upload follow-up, the operator supplied a standalone sketch and
reported that both physical encoders respond when moved. This is evidence
against treating a defective encoder as an established diagnosis; no component
replacement is justified by the prior logs alone.

The supplied sketch maps LEFT to SDA/SCL17/18 on controller0 and RIGHT to8/9
on controller1. Current project firmware maps LEFT to8/9 and RIGHT to17/18.
This is a confirmed configuration difference; which naming matches the physical
wheel still requires correlating one physical wheel with one reported channel.
The project's earlier isolated-motor pairing report must be reconciled with
this new operator evidence before changing feedback channels or direction.

Both readers use address0x36, STATUS0x0B, RAW_ANGLE0x0C, repeated-start register
reads and 100kHz buses. Other differences: standalone samples at20ms, uses
direction+1 on both sides, and assumes .100m wheels; project samples nominally
at10ms, inverts the left tracker and uses .127m wheels. Thus standalone distance
and velocity must not be copied as calibrated project values. At equal counts,
.127m wheels imply 1.27 times the distance computed with .100m wheels.

The provided final stationary excerpt changes right angle38.76→38.67 degrees,
about one count. One count over20ms gives .7324RPM, explaining the small
alternating RPM values without establishing a motion-control defect. The
standalone sketch does not itself command motor movement. The operator's report
of encoder response is recorded separately from autonomous-loop verification.
Physical pin/channel confirmation was requested; no new swap, direction change,
upload or motor test was performed in response to this evidence yet.

### Physical channel identity confirmed by the operator

The operator subsequently confirmed that manually turning only the physical
right wheel changes RIGHT in the supplied standalone sketch. Project
pin_config.hpp was corrected to match that sketch: left SDA/SCL17/18,
right8/9, retaining controller0/1 respectively and 100kHz. README and the wiring
table were synchronized. A host regression now also checks that an independent
right-bus angle change leaves left accumulated counts unchanged.

This supersedes the earlier isolated-jog interpretation of physical channel
identity. Both AS5600 and firmware wheel-control host harnesses passed, and the
normal ESP32-S3 profile built successfully. Upload/read-back evidence is recorded
separately for this correction. Encoder direction signs, motor channel identity,
distance calibration and autonomous physical stability remain separate checks;
no gains or direction signs were changed based on this channel confirmation.

## RC3: nominal route clearance does not ensure disturbed feasibility — OPEN

**Functions:** MotionExecutor::update, footprintCollides, filterGraphForTrolley.
**Reproduce:** test_disturbed_route_stops_at_footprint_limit in simulator/test_navigation.py:
node 11, (.9,1.2,0), seed91, .001 m/s wheel-speed noise, left ratio2,
commissioning .3 m/s, actual navigation_scene.

**Evidence:** around 39.62 s, segment10→11, pose≈(4.255,4.779,-.007),
cross-track≈.021 m, static footprint collision. Rack3 reaches y=4.5; path
y=4.8 leaves .30 m. Half width .245 plus .03 clearance leaves .025 m before
yaw and the axle-offset body are considered. Small drift can exhaust it.

**Cause:** nominal sweep feasibility does not demonstrate robust closed-loop
clearance. **Status:** protective stop PASS, disturbed-route arrival FAIL.
No obstacles, tolerances, footprint or gains were relaxed. Measure actual
footprint and aisle clearance before approving layout/control changes.

## RC4: stale operating documentation — CORRECTED

README's channel table, track and ceiling differed from pin_config.hpp and
navigation.json. README/data contract described automatic faults as E-stop
despite current stopForFault policy. Current descriptions were corrected;
historical dated experiment records remain unchanged. This is document
alignment, not new hardware verification.
