# Data Contracts

The additive distance-execution protocol is documented in
[DISTANCE_NAVIGATION.md](DISTANCE_NAVIGATION.md#communication). Physical destination
selection no longer authorizes movement: ARM and explicit START are required.
`real_uwb` also applies bounded x/y correction to odometry after validation;
heading and wheel displacement remain encoder-derived.

Three JSON documents define every interface in this project: the **position**
sample the navigation system consumes, the **telemetry** it publishes, and the
**configuration** files it loads. Each is validated at runtime, and each is
covered by tests.

## 1. Position sample (input)

The UWB/EKF positioning subsystem publishes processed positions. Raw ranging
values are never consumed by navigation.

```json
{
  "schema_version": 1,
  "trolley_id": "TROLLEY_01",
  "frame_id": "smart_market_map",
  "timestamp_ms": 1000,
  "position": { "x_m": 1.25, "y_m": 2.70 },
  "heading_rad": 0.0,
  "heading_valid": false,
  "quality": 0.95,
  "valid": true
}
```

| Field | Type | Required | Meaning |
|---|---|---|---|
| `schema_version` | integer | yes | must equal `1` |
| `trolley_id` | string | yes | must match the configured trolley |
| `frame_id` | string | yes | must be `smart_market_map` |
| `timestamp_ms` | integer | yes | monotonic milliseconds, non-zero |
| `position.x_m` | number | yes | meters, `+X` right |
| `position.y_m` | number | yes | meters, `+Y` up |
| `heading_rad` | number | no | optional measured/estimated heading, radians CCW from +X |
| `heading_valid` | boolean | no | true only when `heading_rad` is supplied by the active pose source |
| `quality` | number | yes | $[0, 1]$ confidence |
| `valid` | boolean | yes | `false` = unusable measurement |

### Validation rules

Evaluated in this order; the first failure rejects the sample
(`nav::validateMeasurement`). The `MeasurementStatus` code is what the firmware
and simulator report.

| Order | Condition | Status |
|---|---|---|
| 1 | `schema_version != 1` | `BAD_SCHEMA_VERSION` |
| 2 | `frame_id != "smart_market_map"` | `WRONG_FRAME_ID` |
| 3 | `trolley_id` empty | `WRONG_TROLLEY_ID` |
| 4 | `x_m` or `y_m` NaN / infinite | `NON_FINITE_COORDINATE` |
| 5 | `valid == false` | `INVALID_FLAG` |
| 6 | `quality < position.minimum_quality` (default 0.60) | `LOW_QUALITY` |
| 7 | outside the map rectangle by more than `map_margin_m` | `OUT_OF_MAP_BOUNDS` |
| 8 | timestamp zero, or older than `stale_sample_ms` | `STALE_TIMESTAMP` |

The validator also rejects timestamps from the future and quality above 1.
The FSM rejects duplicate or decreasing sample timestamps; delivery does not
refresh the age of an old measurement. Timestamps must use the receiver's
monotonic time base (ESP32 uptime on hardware). External UWB adapters must
synchronise clocks rather than substitute an epoch timestamp. The mock serial
generator anchors its timestamps to the ESP32 telemetry clock before sending.

Numeric overflow, fractional integer fields, truncated ID strings and embedded
NUL characters are rejected rather than silently converted into valid values.
An overflowing serial line is discarded through its delimiter, including when
the line arrives across several transport reads.

Rejected samples increment `invalid_sample_count`; they do **not** by themselves
change the navigation state. If rejections continue, the position ages out and
`POSITION_LOST` stops the trolley after `position.timeout_ms`.

### Wire format

One JSON object per line, `\n` terminated, UTF-8. The console/Serial parser also
accepts an optional `POS:` prefix, so commands and positions can share one link:

```text
POS:{"schema_version":1,"trolley_id":"TROLLEY_01","frame_id":"smart_market_map", ... }
CMD:destination 11
```

The parser is a bounded, allocation-free recursive-descent reader
(`navigation_core/src/json_parser.cpp`) with a 320-byte line buffer. A line split
across transport reads is reassembled; a line that overflows the buffer is dropped
rather than corrupting the next parse. Up to four reassembled samples are buffered
in a FIFO, so a burst is not lost.

## 2. Telemetry (output)

Published at `control.telemetry_rate_hz` (default 5 Hz) as a single JSON line:

```json
{
  "schema_version": 1,
  "trolley_id": "TROLLEY_01",
  "frame_id": "smart_market_map",
  "timestamp_ms": 5000,
  "navigation": {
    "state": "NAVIGATING",
    "error": "none",
    "destination_node": 11,
    "active_waypoint_node": 7,
    "waypoint_index": 2,
    "waypoint_count": 5,
    "distance_to_waypoint_m": 0.72,
    "distance_to_destination_m": 4.15,
    "cross_track_error_m": 0.11,
    "planned_distance_m": 10.0,
    "travelled_distance_m": 3.42,
    "heading_error_rad": 0.05,
    "remaining_distance_m": 4.15,
    "replan_count": 0,
    "position_loss_events": 0,
    "invalid_sample_count": 0,
    "plan_time_us": 12,
    "route_length": 5
  },
  "pose": {
    "x_m": 2.55,
    "y_m": 3.20,
    "heading_rad": 1.12,
    "heading_valid": true
  },
  "control": {
    "linear_velocity_mps": 0.25,
    "angular_velocity_radps": 0.42,
    "left_motor": 0.31,
    "right_motor": 0.64,
    "rotate_in_place": false
  },
  "position_quality": 0.92,
  "position_valid": true,
  "position_fresh": true
}
```

`state` is one of `BOOT`, `IDLE`, `WAITING_FOR_POSITION`, `READY`, `PLANNING`,
`NAVIGATING`, `REPLANNING`, `POSITION_LOST`, `ARRIVED`, `ERROR`,
`EMERGENCY_STOP`. `error` is one of `none`, `invalid position`, `position
timeout`, `invalid destination`, `start node not found`, `route not found`,
`graph invalid`, `config invalid`, `not ready`, `cancelled`,
`emergency stop active`.

Non-finite values are never emitted: every field passes through
`sanitizeFinite()`. The line is produced by `nav::statusToJson()` and the
`TelemetryPublisher` is deliberately separate from the control loop.

### Human readable status

The `status` console command prints the same information as text:

```text
Trolley: TROLLEY_01
State: NAVIGATING
Error: none
Position: (3.21, 4.08)
Heading: 92.5 deg
Start Node: 2
Destination Node: 11
Current Waypoint: 7
Waypoint: 3/5
Distance to Waypoint: 0.48 m
Distance to Destination: 4.15 m
Cross Track Error: 0.11 m
Planned Distance: 10.00 m
Travelled Distance: 3.42 m
UWB Quality: 0.94
Position Valid: yes
Left Motor: 0.43
Right Motor: 0.56
Replans: 0
Position Loss Events: 0
```

## 3. Command contract (input)

Operator or host commands, one per line. An optional `CMD:` prefix is accepted.

| Command | Effect |
|---|---|
| `help` | print the command list |
| `status` | human readable navigation status |
| `graph` | graph summary (node/edge counts) |
| `route` | planned route and distance |
| `position` | latest accepted position |
| `destination <n>` (or `dest <n>`) | request destination node `n` |
| `start` | start/resume navigation to the held destination |
| `stop` | stop and keep the destination |
| `cancel` | cancel navigation and clear the destination |
| `estop` | software emergency stop |
| `clear_estop` | clear the E-stop (does not resume motion) |
| `replan` | force a replan on the next cycle |
| `debug on` / `debug off` | verbose logging |
| dashboard `pid.set` | apply bounded left/right wheel PID gains; resets that controller state |
| dashboard `config.get` | return active configuration and revision |
| dashboard `config.save` | persist the active small runtime configuration to NVS |
| dashboard `config.defaults` | clear NVS overlay; reboot is required |
| dashboard `position.source` | stop navigation and select encoder, mock UWB, or real UWB input |
| dashboard `encoder.zero` | stop motion and zero AS5600/STEP counters while retaining pose |
| dashboard `odometry.set_pose` | stop motion and rebase odometry to finite x/y/heading values |

For a hardware mission using AS5600, the dashboard first sends
`odometry.set_pose` with the selected start node and the operator-entered
heading. It waits for a newer `pose_reset_count` in wheel telemetry before
sending `navigation.destination`. Place the trolley physically at that node
and set heading to its actual orientation; encoder odometry alone cannot
discover its absolute starting position or heading.

`encoder_odometry` navigates from AS5600 odometry. In `real_uwb` mode the
firmware still navigates from AS5600 odometry and compares it with a fresh,
validated UWB fix. A stale/invalid fix, unhealthy encoder, or position gap over
0.50 m removes motor permission and latches a protective FAULT_STOP while navigating. The
separate `position_verification` telemetry packet reports `verified`,
`source_mode`, `uwb_valid`, `uwb_position`, `uwb_quality`, `disagreement_m`, and `uwb_age_ms`. Two disagreeing
sensors cannot establish which one is wrong; an operator must inspect the
placement/calibration and acknowledge the fault with STOP before a new ARM/START.
An operator-commanded E-stop remains separately latched until an explicit reset.

### Wheel-control telemetry

Firmware emits a second NDJSON packet with `type: "wheel_telemetry"`. It carries
left/right target and measured RPM, error, P/I/D terms, corrected RPM output,
saturation and tracking-fault flags, raw AS5600 counts, measured revolutions,
STEP pulse counts, deadline misses, `pose_reset_count`, and `odometry_pose`. The latter always has
`"estimated": true`; STEP counts are not presented as measured wheel travel.

The dashboard merges this packet into its current hardware view but records the
original packet unchanged in JSONL experiment logs.

STEP counts now come from the ISR's unsigned 32-bit per-axis pulse counters
(since boot, wrapping at 2^32), not the motion profile prediction. They still
measure commands, not wheel travel. Encoder wheel revolutions remain the source
for odometry. A gap allowing half a sensor revolution at configured maximum RPM
cannot be unwrapped uniquely: encoder tracking becomes unhealthy until reset.
After such a gap, stop and zero the encoder, then re-establish the physical pose.
The dashboard expires wheel/UWB/navigation streams independently after 1.5 s;
fresh ACKs or another telemetry stream do not validate an old sensor pose.

`encoder_diagnostics.left_read` and `right_read` distinguish acquisition from
tracking. Each has `raw_angle` (latest complete I2C read, counts0–4095),
`timestamp_us` (that read's sample time), `ok` (this cycle completed the status
and angle transactions), and `accepted` (this cycle was also accepted for
tracking). If `ok=false`, the raw value/timestamp are retained historical data.
If `ok=true, accepted=false`, acquisition succeeded but magnet validity or
tracking checks rejected the sample. `left.raw_angle` / `right.raw_angle` and
the existing `left_timestamp_us` / `right_timestamp_us` remain the last accepted
tracker sample; they must not be presented as fresh acquisition after rejection.
Magnet validity failures increment rejected samples, not I2C communication
failures. Rejected data never updates encoder displacement or odometry.

JSON position lines are never mistaken for commands (they start with `{`, or are
explicitly prefixed `POS:`). A malformed command argument is reported, not
guessed: `destination` without a valid integer leaves the argument at `-1`, which
the caller rejects.

The equivalent JSON form for a backend is:

```json
{ "command": "navigate",           "trolley_id": "TROLLEY_01", "destination_node": 11 }
{ "command": "stop",               "trolley_id": "TROLLEY_01" }
{ "command": "cancel_navigation",  "trolley_id": "TROLLEY_01" }
```

## 4. Configuration documents

### `config/map.json`

```json
{
  "map_id": "SMART_MARKET_MAIN",
  "map_version": 1,
  "frame_id": "smart_market_map",
  "width_m": 9.0,
  "height_m": 6.0,
  "origin_x_m": 0.0,
  "origin_y_m": 0.0
}
```

`map_version` must match `graph.json → map.map_version`; a mismatch is rejected so
a stale graph cannot be navigated.

### `config/graph.json`

```json
{
  "map": { "map_id": "SMART_MARKET_MAIN", "map_version": 1, "frame_id": "smart_market_map",
           "width_m": 9.0, "height_m": 6.0 },
  "nodes": [
    { "id": 1, "x_m": 1.5, "y_m": 2.0, "type": "entry", "name": "masuk" }
  ],
  "edges": [
    { "from": 1, "to": 2, "bidirectional": true }
  ]
}
```

* `type` is one of `intersection`, `aisle`, `destination`, `parking`, `entry`,
  `exit`, `checkout`.
* `name` is optional and gives the node a human handle (`produk-susu`). Names
  must be unique (compared case-insensitively) and are resolved to node ids by
  the simulator, so the navigation core still works purely with integer ids.
  `python simulator/main.py --list-nodes` prints the table; `--destination
  produk-susu` selects by name. The name is also what the map label and the
  status panel show.
* `weight_m` is optional; when absent the Euclidean distance is used.
* `bidirectional` defaults to `true`.
* Validation rejects duplicate ids, unknown endpoints, self loops, negative
  weights, non-finite coordinates and an empty node list.

### `config/navigation.json`

Two keys select and shape the actuator:

```json
{
  "drive_kind": "stepper",
  "stepper": {
    "common": {
      "steps_per_revolution": 200,
      "microsteps": 16,
      "max_step_rate_hz": 20000,
      "min_step_rate_hz": 2,
      "max_step_accel_hz_per_s": 5000
    },
    "left":  { "invert_direction": false },
    "right": { "invert_direction": false },
    "enable_odometry": true
  }
}
```

* `drive_kind` is `"stepper"` (NEMA23 + TB6600, STEP/DIR) or `"pwm_h_bridge"`
  (DC motor, duty cycle). The navigation algorithms are identical either way.
* `microsteps` must match the TB6600 DIP setting.
* `max_step_rate_hz` must not exceed the firmware STEP timer base
  (`kStepperTimerBaseHz`, 20 kHz), or the pulse train cannot be generated.
* `invert_direction` flips the DIR level for a motor mounted mirrored.
* `position.source` is one of `real_uwb`, `external_mock_uwb`, or
  `encoder_odometry`.
* `encoders` configures AS5600 resolution, axle ratio, direction, filtering,
  plausible-speed bound, and stale timeout.
* `wheel_velocity_control` configures independent left/right PID controllers,
  output limits, zero deadband, and persistent tracking-error detection.
* `control.wheel_rate_hz` defaults to 100 Hz and is validated within 20–500 Hz.

See [README §11](../README.md#11-configuration-parameters) for the rest of the
parameter table. Every value is range-checked; a failure yields `CONFIG_INVALID` and the
motors stay stopped. Cross-field rules include
`max_cross_track_error_m <= replan_cross_track_error_m`,
`min_linear_speed_mps <= max_linear_speed_mps`, and
`max_wheel_speed_mps >= max(max_linear_speed_mps, 0.5 * max_angular_speed_radps *
wheel_base_m)` (the two twists the speed policy can actually request, since it
never asks for full speed and full turn simultaneously).

### `config/simulator.json`

Describes the experiment environment only: window geometry, physics, the UWB
sensor model, logging paths and render options. It never contains navigation
parameters.

## 5. Experiment artefacts

### CSV telemetry (`logs/`)

One row per logged cycle. Columns:

```text
timestamp_ms, sim_time_s, true_x_m, true_y_m, true_theta_rad,
measured_x_m, measured_y_m, nav_x_m, nav_y_m, estimated_heading_rad,
target_x_m, target_y_m, target_bearing_rad, heading_error_rad,
distance_to_waypoint_m, distance_to_destination_m, cross_track_error_m,
position_error_m, linear_velocity_mps, angular_velocity_radps,
left_motor, right_motor, navigation_state, active_waypoint_node,
waypoint_index, waypoint_count, destination_node, position_quality,
position_valid, uwb_fault, replan_count, position_loss_events,
invalid_sample_count
```

`true_*` is ground truth (evaluation only), `measured_*` is the UWB output,
`nav_*` is what the core used.

`completed` distinguishes a finished route from a run the operator stopped early
(closing the window, quitting mid-route). Route-completion metrics - path
efficiency, destination error, cross-track error, heading error - are only
meaningful when `completed` is true; on an interrupted run they are left
unevaluated and `benchmark_overall` is `INCOMPLETE` rather than `FAIL`, so
stopping the simulator never looks like a navigation fault.

### JSON summary (`results/`)

Actual output of `scenario_04_moderate_uwb_noise` (sigma = 0.10 m), abridged.
Note `uwb_measured_distance_m` is 34.89 m: that is the length of the *noisy
measurement stream*, roughly three times the true 11.66 m path, which is exactly
why travelled distance is taken from ground truth.

```json
{
  "scenario": "scenario_04_moderate_uwb_noise",
  "success": true,
  "completed": true,
  "final_state": "ARRIVED",
  "planned_distance_m": 11.3045,
  "travelled_distance_m": 11.6641,
  "ground_truth_distance_m": 11.6641,
  "uwb_measured_distance_m": 34.8887,
  "wheel_odometry_distance_m": 11.6641,
  "ideal_path_distance_m": 11.3038,
  "excess_distance_m": 0.3596,
  "path_efficiency_percent": 96.9,
  "completion_time_s": 30.16,
  "uwb_rmse_m": 0.1152,
  "nav_input_rmse_m": 0.1152,
  "mean_absolute_heading_error_deg": 12.74,
  "max_absolute_heading_error_deg": 69.71,
  "mean_absolute_angular_velocity_radps": 0.2621,
  "max_absolute_angular_velocity_radps": 1.3388,
  "motor_command_change_count": 759,
  "steering_reversal_count": 46,
  "large_steering_correction_count": 150,
  "mean_cross_track_error_m": 0.1572,
  "max_cross_track_error_m": 0.3924,
  "destination_error_m": 0.0594,
  "replan_count": 0,
  "samples_received": 302,
  "samples_valid": 302,
  "samples_invalid": 0,
  "samples_dropped": 0,
  "position_timeout_events": 0,
  "benchmarks": {
    "destination_error_m": {"value": 0.0594, "pass": 0.2, "warn": 0.3, "direction": "max",
                            "status": "PASS"}
  },
  "benchmark_overall": "PASS",
  "mean_position_error_m": 0.1013,
  "max_position_error_m": 0.2987,
  "position_loss_events": 0,
  "route": [1, 2, 3, 7, 11],
  "random_seed": 12345,
  "finish_reason": "destination reached"
}
```

The values above are copied from a real
`results/scenario_04_moderate_uwb_noise_run001_*_summary.json`; a run rewrites the
file, so `results/` is authoritative if the two ever disagree.

## 6. Fixtures

| File | Consumed by |
|---|---|
| `test_data/route_fixtures.json` | `tests/test_command_parser` (C++) and the simulator's fixture checks |
| `test_data/scenarios.json` | scenario definitions, regenerated from `scenario.py` |
| `test_data/uwb_valid.jsonl` | clean position stream |
| `test_data/uwb_noise.jsonl` | σ = 0.10 m noise |
| `test_data/uwb_dropout.jsonl` | 1.5 s gap |
| `test_data/uwb_invalid.jsonl` | `valid=false` and low quality samples |
| `test_data/uwb_jump.jsonl` | 1.5 m position jump |

Regenerate with `python scripts/generate_route_fixtures.py` and
`python scripts/generate_test_data.py`; verify with `--check`.


## Calibration extension

The existing protocol v1 transport accepts `calibration.arm` (`confirmed: true`),
`calibration.move` (`left_m`, `right_m`, `speed_mps`) and `calibration.heartbeat`.
A move needs a fresh successful arm, healthy AS5600s, watchdog, stationary
starting state and no navigation/manual owner. Wheel distance is bounded to
+/-3 m, speed to .005?.15 m/s; heartbeat expiry is 350 ms. Stop and E-stop retain
priority. Relative 360-degree turns are wheel-distance commands and are not wrapped.

`geometry.set` carries `left_diameter_m`, `right_diameter_m`, `effective_track_m`.
`geometry.replace` carries the full named `geometry` object. Application is
stationary-only, owned by the wheel task, and resets control integrators.
`config.get` returns schema 2 with geometry, firmware version and enabled
encoder/watchdog/NVS capabilities. `config.save` remains explicit.
Read-back also exposes `left_motor_invert`, `right_motor_invert`,
`left_encoder_invert`, and `right_encoder_invert` as booleans so commissioning
can verify the effective polarity, including any persisted overrides.
`left_step_pin`, `right_step_pin`, `left_encoder_sda`, and `right_encoder_sda`
identify the compiled wheel-channel mapping; their values come from `pin_config.hpp`.
NVS schema 2 uses namespace `trolley-cal-v2`, with CRC, last-good backup and exact read-back.
The old namespace is preserved but not automatically imported.

`wheel_telemetry` includes `continuous_heading_rad` and `calibration` with numeric
state (0 disarmed, 1 armed, 2 driving, 3 settling, 4 complete, 5 fault, 6 E-stop),
left/right remaining metres and fault text. The dashboard retains a distinct
`wheel_timestamp_ms` when merging packets so navigation messages cannot make
an old wheel sample look new. The serial command buffer is now 1536 bytes to
hold complete geometry; overflowing lines still discard through the delimiter.
