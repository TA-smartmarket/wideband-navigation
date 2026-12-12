# Distance navigation implementation report

Date: 2026-12-07. Evidence is local software, simulation and compiler evidence.
No physical trolley operation or firmware upload was performed.

Follow-up: dashboard missions now retain the last pose, heading and encoder
travel; an explicit reset returns to START. Simulation speed (0.05–0.50 m/s)
and playback rate (1x–10x) have separate controls. This follow-up passed 146
native cases, 49 dashboard cases and 8 JavaScript cases, including B1-to-B4
continuation, stopping between nodes, reset, and bounded speed settings.
The commissioning firmware rebuilt successfully (85156 RAM bytes, 574873 flash
bytes); it was not uploaded. Route fixtures were regenerated from the current
user-edited graph without reverting its node coordinates. Tables below retain
the original implementation checkpoint results.

## 1. Repository audit findings

Inspected README, architecture/data contracts, versioned map/graph/navigation
and simulator configuration; graph/Dijkstra, C ABI, FSM/follower, PID, encoder,
odometry, geometry/obstacle and calibration sources; ESP32 task setup, GPIO
configuration, STEP driver, encoder/wheel control, serial/MQTT and NVS code;
dashboard API/models/bridges, Three.js/calibration pages; simulator bindings,
plant/engine and relevant native/dashboard tests.

The repository already had Dijkstra, dual-bus AS5600 acquisition, signed
multi-turn counters, filtered velocity, wheel PIDs, odometry, hardware STEP
timing, latched E-stop, manual heartbeat, calibration and CRC-protected NVS.
The missing link was a measured-distance route executor. The browser simulator
also animated a polyline independently, and firmware maintained configuration
copies in C++ source. Native tests exposed a PID defect: saturation manufactured
an integral bias even with zero integral gain, preventing accurate turns.

The official map remains 9 by 6 metres. Its existing twelve nodes/fourteen edges
were not edited. Node 1 is the entry; destination nodes include products 10 and
11. The new firmware scene snapshot contains the existing three runtime racks;
it does not invent a new store layout. Coordinates remain metres, bottom-left
origin, +X right, +Y up, CCW angles from +X.

Existing unrelated working-tree changes were retained. No Git reset, upload,
commit, push or new dependency was introduced.

## 2. Architecture changes

The portable `MotionExecutor` runs inside `NavigationFsm`. It derives metric
segments from the existing shared Dijkstra path and executes measured rotation,
translation and settling. It owns distance/heading control; the existing wheel
task owns wheel velocity PIDs and STEP generation. Segment baselines retain
global encoder/odometry state. Original FSM/C ABI numeric state codes remain
compatible; executor detail is additional telemetry.

Portable footprint functions now filter translating edges, validate selected
turns and check current/predicted footprints. A shared map signature prevents
dashboard/firmware scene mismatch from arming. Firmware embeds the actual JSON
files through PlatformIO. Python supplies quantized sensor observations to the
C++ tracker/odometry/executor; browser simulation uses that same engine through
the local API. No Python navigation or odometry algorithm was added.

UWB-assisted firmware retains the external processed-position contract and EKF
ownership. Valid fixes can make bounded global x/y corrections; heading and
wheel displacement stay encoder-derived. Loss/disagreement keeps the strict
latched-stop policy.

## 3. Files created

- `navigation_core/include/navigation/motion_executor.hpp`
- `navigation_core/src/motion_executor.cpp`
- `config/navigation_scene.json`
- `tests/test_motion_executor/test_main.cpp`
- `dashboard/test_distance_navigation.py`
- `docs/DISTANCE_NAVIGATION.md`
- `docs/DISTANCE_IMPLEMENTATION_REPORT.md`

## 4. Files modified by this implementation

| Area | Files |
|---|---|
| Portable interfaces | `navigation_config.hpp`, `navigation_fsm.hpp`, `types.hpp`, `c_api.h`, `calibration.hpp`, `odometry.hpp`, `command_parser.hpp` |
| Portable implementation | `config_loader.cpp`, `navigation_config.cpp`, `navigation_fsm.cpp`, `c_api.cpp`, `calibration.cpp`, `odometry.cpp`, `pid.cpp`, `telemetry.cpp`, `command_parser.cpp` |
| Firmware interfaces | `app_config.hpp`, `app_context.hpp`, `serial_protocol.hpp`, `wheel_control.hpp`, `config_store.hpp` |
| Firmware implementation | `app_context.cpp`, `main.cpp`, `serial_protocol.cpp`, `wheel_control.cpp`, `config_store.cpp`, `mqtt_telemetry.cpp`, `telemetry.cpp` |
| Dashboard | `main.py`, `models.py`, `serial_bridge.py`, `static/app.js`, `static/index.html`, `static/styles.css`, `static/calibration.html`, `static/calibration.js` |
| Simulator | `main.py`, `smart_trolley_sim/native_core.py`, `simulation.py`, `trolley.py` |
| Configuration/test | `platformio.ini`, `config/navigation.json`, `tests/test_waypoint_fsm/test_main.cpp` (larger telemetry buffer) |
| Configuration validator | `scripts/validate_config.py` (execution limits and firmware scene) |
| Existing docs | `README.md`, `docs/architecture.md`, `docs/data_contract.md`, `docs/esp32_firmware.md`, `docs/SAFETY_AND_COMMISSIONING.md` |

Portable source filenames in this table are relative to `navigation_core/`;
firmware filenames are relative to `firmware/include/` or `firmware/src/`.
This list describes this implementation, rather than attributing every existing
Git working-tree modification to this task.

## 5. Mathematical models implemented

Reused AS5600 unwrap and calibrated per-wheel circumference/count conversion,
independent signed wheel travel, differential inverse/forward kinematics and
stable constant-curvature SE(2) odometry. Added signed segment projection,
relative rotation targets, braking-constrained distance control, bounded speed
ramps and measured settling. Reused filtered PID/anti-windup and corrected the
zero-`ki` saturation bias. Added bounded UWB x/y correction without resetting
distance/heading. Equations and nominal 90-degree wheel/count targets are in
[the navigation guide](DISTANCE_NAVIGATION.md#measured-motion-model).

## 6. Navigation workflow

Known physical START and operator heading -> encoder pose reset acknowledgement
-> product/node preview -> PREPARE destination -> ARM -> explicit START ->
shared Dijkstra -> checked ROTATE/MOVE_LINEAR/WAIT segments -> STOP -> ARRIVED.
Pausing retains segment baselines; manual takeover ends autonomous ownership.
Cancellation and E-stop cannot silently resume an old plan. Encoder faults,
timeouts, unsafe footprint/corridor conditions and invalid execution stop motion.

ARM expires after five seconds. Autonomous motion packets carry boot/map IDs,
increasing command IDs and receiver-uptime timestamps, with a 350 ms freshness
bound. Retained/duplicate MQTT publishes are excluded. Pose initialization is
confirmed from an actual wheel-task reset counter before arming.

## 7. Build results

The ESP32-S3 N16R8 board definition and existing TB6600 timer implementation were
retained. Normal, mock, MQTT closed-loop-check and USB commissioning profiles
compiled successfully during integration. Builds do not verify wiring or motor
operation. The native C++ shared library also builds and is loaded by the tests
and dashboard.

| Final profile | RAM bytes / 327680 | Application flash bytes / 6553600 |
|---|---:|---:|
| `esp32-s3-devkitc-1` | 138608 | 983397 |
| `esp32-s3-devkitc-1-mock` | 138608 | 983397 |
| `esp32-s3-closed-loop-check` | 118084 | 665473 |
| `esp32-s3-commissioning` | 85116 | 574693 |

The local ignored bench configuration was inspected without printing network
credentials. It enables wheel feedback and motor/STEP output, but disables the
task watchdog and NVS, and selects mock positions. Consequently the local
default/mock builds must not be described as commissioned navigation firmware:
the new ARM gate rejects autonomous motion without the watchdog. Use
`esp32-s3-commissioning`, which ignores local secrets and enables watchdog,
encoder feedback and NVS, for the documented USB commissioning procedure.

## 8. Test results

| Check | Evidence |
|---|---|
| `pio test -e native` | 145 cases passed across 10 suites |
| New executor suite | 11 cases passed; full route/turns, reverse progress, pause/resume, stale feedback, timeout, E-stop/arming, actual scene, PID regression, bounded correction and malformed configuration |
| Dashboard Python discovery | 46 cases passed, including real-map instruction metadata, end-to-end encoder browser-engine arrival, validation before configuration writes and fresh boot/map command metadata |
| Simulator metrics | 3 cases passed |
| JavaScript controls/WebSocket | 6 cases passed; typing/shortcut isolation, manual release/freshness and socket recovery |
| Main/calibration JavaScript | Node syntax checks passed |
| Configuration validator | 9 by 6 metre map, 12 nodes, 14 edges, valid navigation/simulator config |
| Route/scenario fixtures | `generate_route_fixtures.py --check` and `generate_test_data.py --check` passed |
| Legacy UWB scenario suite | 14/14 behavioural expectations met |
| Encoder-only headless run | ARRIVED at node 11; approximately 8.39 m planned, 8.33 m plant translation, 98.7 s simulated duration, approximately 0.02 m plant destination error |
| Browser | Route/edge labels and 23 motion-limit fields loaded; simulation progress and segment statuses advanced; PAUSED then MOVING observed through the page controls; no console errors observed |

Simulator accuracy is a model result, not measured physical accuracy. The
legacy suite's quality labels are distinct from its behavioural expectations:
scenario 08 reached ARRIVED but retained a FAIL quality benchmark; scenario 11
intentionally reached ERROR for an unreachable goal. Several injected-fault
scenarios retain WARNING quality results. These are not fourteen perfect
navigation-quality scores.

Intermediate failures were corrected: the first telemetry test used an obsolete
1024-byte buffer, a legacy obstacle test did not define room dimensions, Unity
did not enable double assertion macros, and a simulation inherited a DC-motor
deadband/centreline clearance inappropriate for the physical footprint path.
No test result was fabricated and no physical test was substituted by odometry.

## 9. Remaining issues and limits

- Static planning validates the selected Dijkstra route. A blocked turn rejects
  that route rather than searching a higher-dimensional heading-state detour.
  Routes stop at collinear waypoints; continuous collinear execution is optional
  and was not added.
- Polylines require explicit intermediate graph nodes. Firmware graph/scene
  changes require a deliberate snapshot, rebuild and upload; no new map-flash
  persistence protocol was introduced.
- The fourteen original UWB fault drills remain separate from the new encoder
  simulation. `--encoder` is a single-scenario headless option; the browser is
  the interactive encoder-mode visualization.
- Real slip and absolute physical accuracy cannot be inferred from encoder
  counts alone. Static obstacles do not provide dynamic collision avoidance.
- Task rates are explicit build-time periods; changing control JSON rates needs
  corresponding task-period changes and a rebuild. No runtime scheduler editor
  was introduced.
- Native math and firmware compilation do not exercise NVS power interruption,
  network jitter on the actual board, ISR electrical timing or loaded mechanics.
  Historical generated benchmark artifacts and Android/MATLAB applications were
  not regenerated or exercised for this change.

## 10. Hardware validation requirements

Verify the existing centralized GPIO assignments, AS5600 I2C buses/magnets and
direction, TB6600 enable polarity, isolation/logic levels, microstep/current DIP
settings, pulse timing, actual wheel diameters, effective track, axle reference,
caster/overhang footprint, tag offset and independent power-removing E-stop.
Measure RAM/stack/timing margins and watchdog behaviour under real network load.
Test NVS save/read-back/reboot and interrupted-write fallback. Holding torque
does not establish running torque or payload capability.

## 11. Exact build and upload commands

From the repository root:

```powershell
$env:PATH = 'C:\msys64\ucrt64\bin;' + $env:PATH
python scripts/validate_config.py
pio test -e native
pio run -e esp32-s3-commissioning
pio run -e esp32-s3-devkitc-1
pio run -e esp32-s3-devkitc-1-mock
pio run -e esp32-s3-closed-loop-check
```

Only after the operator verifies wiring, safety interlocks and upload port:

```powershell
pio run -e esp32-s3-commissioning --target upload --upload-port COM9
pio device monitor --port COM9 --baud 115200
```

COM9 is an example, not a verified port for a connected trolley. Neither upload
command nor motor control was executed in this session.

## 12. Hardware commissioning instructions

Follow the nine stages in
[DISTANCE_NAVIGATION.md](DISTANCE_NAVIGATION.md#simulation-and-commissioning):
wheels-raised direction/E-stop verification; multi-turn counts; measured 0.5,
1, 2 and 3 m moves; measured 45/90/180 degree turns; multi-waypoint straight,
L and U routes; full product route; incremental payload repeats; UWB comparison.
Begin at 0.05 m/s in a controlled unobstructed area. Record externally measured
distance/angle/position errors, payload, duration and outcome for each run.
