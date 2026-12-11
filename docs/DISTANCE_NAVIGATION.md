# Distance waypoint navigation

The firmware runs the portable C++ `MotionExecutor`, inside the existing
`NavigationFsm`. Python owns sensor and plant simulation, transport, rendering
and storage. It does not implement route planning, motion execution or odometry.
The original `NavState`/C ABI numeric codes remain stable; the more detailed
`navigation.execution_state` reports the instruction executor state.

## Operator workflow

1. Verify the wiring and effective build flags using the commissioning guide.
   Physically place the rear drive axle at START, with its measured heading.
2. Select HARDWARE, connect, and request `config.get`. Select encoder odometry
   for independent commissioning, or real UWB for encoder motion with UWB
   correction and verification. External mock UWB is a development input, not
   replacement encoder feedback.
3. Select a product/node. The route is a preview only. **PREPARE MISSION** sets
   the selected start pose, waits for an encoder pose-reset acknowledgement and
   selects the destination. It does not authorize autonomous motion.
4. Press **ARM**, then **START NAVIGATION** within five seconds. Healthy fresh
   encoders, an initialized pose, stopped wheels, an enabled watchdog, and a
   matching firmware map are required. ARM is consumed by START.
5. PAUSE stops the current instruction. RESUME continues with its original
   encoder baseline. CANCEL clears the mission; E-stop latches and immediately
   cuts STEP output. Clearing E-stop never resumes a mission.
6. ARRIVED is reported after the final encoder/position/heading and settling
   checks. The trolley waits for another explicitly armed mission.

The ASCII development console also supports `CMD:destination 11`, `CMD:arm`,
`CMD:start`, `CMD:pause`, `CMD:resume`, `CMD:cancel`, and `CMD:estop`.
Initialization must still occur before arming; sending a destination alone does
not move the physical trolley. The legacy UWB-only follower remains available
in the desktop fault suite. Physical firmware always enables distance execution.

## Map and instruction contract

`config/graph.json` retains the existing twelve nodes and fourteen edges, in
metres, on the original 9 by 6 metre map. Node 1 is `masuk`; product destination
nodes include 10 (`produk-susu`) and 11 (`produk-roti`). Product-to-node mappings
remain in the scene editor. No illustrative eleven-metre route is hardcoded.

Edges default to geometric metric length and preserve their direction. Disabled
edges are excluded. Polylines must be represented by connected intermediate
nodes; unsupported polyline geometry is rejected rather than executed as a
straight shortcut. The geometry-aware graph filter uses physical edge lengths
and samples the full translating footprint. Every turn on the selected route
is checked with the existing swept-footprint routine. Wall boundaries apply.
An unsafe selected manoeuvre rejects the mission; the executor does not attempt
an unplanned obstacle detour. The scene is static and cannot observe people.

`POST /api/route` returns nodes, segment lengths, cumulative lengths, segment
headings, normalized relative rotations, translation-time lower bound, an
approximate mission time, map signature, and `ROTATE`, `MOVE_LINEAR`, `WAIT`,
`STOP`, `ARRIVED` instructions. PID settling can exceed the profile estimate.
WAIT represents measured settling, not an open-loop delay.

`platformio.ini` embeds `graph.json`, `navigation.json` and
`navigation_scene.json` directly. `app_context.cpp` no longer maintains a
second hand-edited configuration. The dashboard's **SAVE MAP SNAPSHOT FOR
FIRMWARE BUILD** writes the current scene to `navigation_scene.json`; rebuild
and explicitly upload after intentionally changing the hardware map. ARM checks
a shared C++ signature over numeric graph and obstacle geometry against the
connected device. The signature detects accidental mismatch; it is not an
authentication mechanism.

## Measured motion model

For each wheel, `K = pi * effective_diameter / encoder_counts_per_revolution`.
The two independent AS5600 trackers retain signed 64-bit multi-turn counts;
rollover, stale sampling, magnet/I2C failures and implausible RPM are handled by
the existing acquisition and tracker code. Invalid half-turn sampling gaps need
explicit recovery. Velocity filtering does not smooth accumulated displacement.

With measured wheel increments `dl`, `dr`, effective track `B`:

```text
ds = (dr + dl) / 2
dtheta = (dr - dl) / B
theta_mid = theta + dtheta / 2
chord_scale = sinc(dtheta / 2)
x += ds * chord_scale * cos(theta_mid)
y += ds * chord_scale * sin(theta_mid)
theta = normalize(theta + dtheta)
```

Rotation targets are `left = -B * delta_heading / 2` and
`right = +B * delta_heading / 2`; wheel-count targets follow from the calibrated
diameters. At 0.127 m diameter and 0.42 m track, a 90-degree rotation requires
about 0.329867 m, or 3386.46 encoder counts, per wheel in opposite directions.

Translation progress integrates signed chassis displacement projected onto the
planned segment. Reverse motion reduces progress; equal/opposite wheel motion
does not increase it. Every segment keeps its own encoder baseline; global
encoder counts and odometry are not reset at waypoints. Completion also requires
agreement with the target position. Completed segments are credited within the
configured acceptance tolerance, so completed planned length can differ slightly
from measured physical travel. Encoder-only navigation cannot detect ground
slip independently; external ground truth remains necessary.

The distance P controller and heading/rotation PID produce body velocities.
Inverse kinematics produces wheel targets for the existing independent wheel
velocity PIDs and timer-driven STEP generation. The braking envelope is
`sqrt(2 * deceleration * remaining_distance)` and commands respect acceleration
and deceleration bounds. The commissioning speed bounds translation and the
wheel speeds of in-place turns (`omega <= 2 * commissioning_speed / B`).
Near the destination, settling requires low measured linear and angular speeds,
distance tolerance, heading tolerance and a continuous settling interval.
Instruction timeout, encoder failure, corridor violation or footprint collision
stops the route. Physical firmware cancels the route and reports FAULT_STOP on
executor faults. This does not engage the operator's E-stop. Inspect the cause,
then use STOP or prepare/ARM a new mission; recovery requires new motion commands.

In real-UWB mode, only fresh, validated, increasing-time fixes are used. An
optional measured tag offset is transformed to the axle frame. Accepted global
corrections adjust only x/y, with bounded gain and maximum step per fix. They
do not alter wheel displacement, accumulated travel or heading. UWB loss or
excessive disagreement latches the existing strict stop policy. This does not
replace the external team's EKF.

## Configuration and persistence

The calibration page `/calibration` contains **Waypoint execution limits**.
It can save host defaults, apply limits to stopped firmware, import/export its
working JSON, request device read-back and explicitly save NVS. Firmware rejects
changes while an autonomous instruction, manual motion or calibration move owns
the actuator. Applying limits consumes arming and requires a new ARM/START.
Read back the active values before saving NVS. A queued response is not proof
that a hardware command was applied.

| Configuration key | Initial value / meaning |
|---|---|
| `geometry.left_effective_diameter_m`, `right_effective_diameter_m` | 0.127 m independently |
| `geometry.effective_track_width_m` | 0.42 m |
| `execution.commissioning_speed_mps` | 0.10 m/s; begin bench/floor commissioning at 0.05 |
| `motion.max_linear_speed_mps` | 0.50 m/s nominal operating ceiling |
| `motion.max_linear_accel_mps2` | 0.35 m/s² |
| `execution.max_deceleration_mps2` | 0.35 m/s² |
| `execution.distance_kp` | 1.0 per second, bounded distance controller |
| `execution.distance_tolerance_m` | 0.03 m |
| `execution.heading_tolerance_rad` | 0.035 rad, approximately 2 degrees |
| `execution.settled_linear_mps`, `settled_angular_radps` | 0.015 m/s, 0.03 rad/s |
| `execution.settling_ms` | 300 ms continuous measured settling |
| `execution.instruction_timeout_ms` | 120000 ms, excluding explicit pause |
| `execution.clearance_m` | 0.03 m beyond the configured static footprint |
| `execution.uwb_correction_gain`, `uwb_correction_step_m` | 0.1, at most 0.005 m per accepted fix |
| `execution.uwb_max_disagreement_m` | 0.50 m; larger gap stops |
| `control.navigation_rate_hz`, `wheel_rate_hz` | 20 Hz, 100 Hz; firmware task periods remain compile-time constants |

Existing CRC-protected geometry/PID NVS records remain compatible. Motion limits
are stored in an additional CRC-protected record paired by configuration
revision, with a previous-record fallback. A missing or invalid motion overlay
uses repository defaults. NVS power-interruption behaviour still needs physical
testing. Changing task frequencies requires matching firmware scheduling and a
rebuild, not merely changing a JSON number.

## Communication

Existing MQTT topics and protocol version 1 remain. New command types are
`navigation.arm`, `navigation.start`, `navigation.pause`, `navigation.resume`,
`navigation.cancel`, and `motion.configure` (full `motion` and `execution`
objects). ARM/START/RESUME carry `boot_id`, increasing `command_id`, receiver
uptime `timestamp_ms`, and `map_signature`. Firmware rejects commands older
than 350 ms, future timestamps, duplicates, wrong boot/map IDs and retained or
duplicate MQTT publishes. The host derives this metadata from fresh device
configuration and telemetry. ASCII console commands remain an explicit local
development interface.

Navigation telemetry adds `execution_state`, `execution_error`, `route_id`,
`armed`, `segment_index`, current/next nodes, segment target/progress/remaining,
validated route progress, percentage and elapsed time. Existing navigation state
codes remain unchanged. Wheel telemetry adds signed encoder counts, individual
wheel displacements, measured linear/angular speeds, signed chassis distance,
absolute translation and total physical wheel travel. Absent measurements stay
N/A. The dashboard also offers route, labels, coordinates, edge metres,
odometry trajectory, UWB and position-error visibility controls.

## Simulation and commissioning

Dashboard simulation continues from the last measured pose when selecting a new
destination, including after a stop. **RESET KE START** explicitly returns it to
the selected START NODE. Consecutive missions retain encoder totals and heading;
an off-node entry leg is planned and checked by the shared C++ executor. A map
edit requires reset before reusing an old simulation session.

The simulation panel sets trolley speed from 0.05 to 0.50 m/s (default 0.30),
and wall-time playback from 1x to 10x. Trolley speed is applied while stopped;
playback can change during a mission and retains the fixed physics/control
timestep. These controls do not change firmware or hardware configuration.

```powershell
$env:PATH = 'C:\msys64\ucrt64\bin;' + $env:PATH
pio test -e native
python -m unittest discover -s dashboard -p 'test_*.py'
python simulator/main.py --headless --all --no-log
python simulator/main.py --headless --encoder --scenario 1 --destination 11 --no-log
```

`--encoder` uses simulated quantized AS5600 angles, the portable unwrap and
odometry code, the same instruction executor, and the existing trolley plant.
It starts at the map entry node unless `--start-at` is specified. The fourteen
legacy scenarios retain their UWB-only fault-test semantics. Browser simulation
uses the encoder engine through the local server; it never sends motor commands
to the serial/MQTT bridge.

Commissioning stages, with independently measured ground truth:

1. Wheels raised: verify GPIO, driver enable polarity, DIR conventions, current,
   microstep DIP setting, pulse widths/setup/hold, encoder magnets and E-stop.
2. Verify signed multi-turn counts and both rollover directions independently.
3. At low speed, measure 0.5, 1, 2 and 3 m translations. Calibrate each effective
   diameter with `D_new = D_old * actual_distance / encoder_distance`.
4. Measure clockwise/counterclockwise 45, 90 and 180 degree turns. Calibrate
   `B_new = (right_distance - left_distance) / actual_angle_rad`.
5. Verify a straight route with several waypoints and settling at each one.
6. Verify L and U routes, static clearance, pause/resume and cancellation.
7. Run START to each selected product on the verified physical map.
8. Repeat with increasing payload up to the intended 8–10 kg, monitoring missed
   steps, slip, stopping distance, current and temperature.
9. Compare encoder-only and UWB-assisted runs, including loss/disagreement.

For every run record target, encoder distance, independently measured distance,
absolute/percentage error, target and actual heading, heading error, final
position error, execution time, payload and outcome. Existing calibration exports
support externally measured results. Do not infer running torque from the 2 Nm
holding-torque rating or infer real wheel motion from STEP counts.

No upload, motor energization, independent E-stop validation, payload test or
physical accuracy measurement was performed by this implementation session.
