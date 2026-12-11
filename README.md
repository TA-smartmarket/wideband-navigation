# Smart Trolley Autonomous Navigation System

Distance-based firmware navigation now uses explicit **PREPARE → ARM → START**.
See [the distance-navigation guide](docs/DISTANCE_NAVIGATION.md) for shared-C++
instructions, encoder simulation, map synchronization, configuration and commissioning,
and [the implementation report](docs/DISTANCE_IMPLEMENTATION_REPORT.md) for current evidence.

**Design and Development of an Autonomous Smart Trolley Navigation System Based on UWB Using the Dijkstra Algorithm for Path Planning**

An indoor smart-market trolley that plans the shortest route through a graph
using **Dijkstra** and follows it with a **differential-drive PID controller**
on an **ESP32-S3**. Hardware missions can use AS5600 encoder odometry for
position; the real-UWB mode checks that odometry against an external UWB/EKF
position fix before allowing autonomous motion.

This repository contains the navigation subsystem only: positioning (UWB/EKF),
the market backend and the customer application are external modules with
documented interfaces.

---

## 1. Objective

Navigate autonomously from the trolley's current position to a selected
destination node inside a Smart Market:

1. receive the current position from the UWB positioning subsystem,
2. snap it onto the navigation graph,
3. load static obstacles from the positioning scene,
4. exclude graph edges that intersect those obstacles,
5. compute the shortest safe route with Dijkstra,
6. convert that route into waypoints,
7. estimate heading from successive positions,
8. generate linear/angular velocity commands,
9. convert them into left/right wheel commands,
10. drive the motors through a PID heading controller,
11. detect waypoint arrival and advance automatically,
12. detect route deviation and replan,
13. detect invalid or lost positioning and stop safely,
14. detect destination arrival and stop,
15. publish telemetry for external modules.

## 2. Architecture

```mermaid
flowchart LR
    UI[Smart Market UI]
    SERVER[Smart Market Server]
    UWB[UWB + EKF Positioning]
    ESP[ESP32-S3 Navigation]
    MOTOR[Motor Driver]
    WHEELS[Trolley Motors]

    UI --> SERVER
    SERVER -->|destination / map / static scene| ESP
    UWB -->|x, y, quality, valid| ESP
    ESP -->|left / right command| MOTOR
    MOTOR --> WHEELS
    ESP -->|telemetry| SERVER
```

Three layers, one algorithm implementation:

```text
        navigation_core/  (portable C++17, no Arduino, no I/O)
                 |
       +---------+---------+
       |                   |
  simulator/           firmware/
  (Python + ctypes)    (ESP32-S3, Arduino, FreeRTOS)
       |                   |
   mock UWB            Serial / real UWB adapter
```

The desktop simulator does **not** reimplement navigation. It loads the same C++
sources as a host shared library (`build/native/navcore.dll`) and drives them
through a small C ABI (`navigation_core/include/navigation/c_api.h`). Dijkstra,
the waypoint manager, the PID and the state machine are therefore literally the
same code in both environments. See [docs/architecture.md](docs/architecture.md).

## 3. Directory structure

Lihat juga [indeks dokumentasi](docs/README.md) dan
[peta struktur repository](docs/PROJECT_STRUCTURE.md) untuk penjelasan singkat
tentang kepemilikan setiap folder, batas layer, dan file generated yang tidak
perlu ditampilkan di Explorer.

```text
smart-trolley-navigation/
├── README.md                     this file
├── platformio.ini                native + ESP32-S3 environments
├── navigation_core/              portable C++17 navigation algorithms
│   ├── include/navigation/       public headers
│   └── src/                      implementation
├── firmware/                     ESP32-S3 firmware (Arduino + FreeRTOS)
│   ├── include/                  app_config, pin_config, drivers
│   └── src/                      main.cpp, motor driver, telemetry
├── simulator/                    desktop 2D simulator (Python + pygame)
│   ├── main.py                   entry point
│   └── smart_trolley_sim/        simulator package
├── config/                       map.json, graph.json, navigation.json, simulator.json
├── tests/                        C++ unit + integration tests (Unity)
├── test_data/                    JSONL UWB fixtures, scenarios, route fixtures
├── scripts/                      build/test/mock-position tooling
├── wokwi/                        optional ESP32 logic-only test environment
├── docs/                         architecture, algorithms, contracts, guides
├── logs/                         simulator CSV telemetry (generated)
└── results/                      simulator JSON summaries (generated)
```

## 4. Requirements

| Component | Requirement |
|---|---|
| Python | 3.9+ (3.11 tested), `pygame`, `numpy` |
| C++ toolchain | g++ 9+ / clang++ (host build of the navigation core) |
| PlatformIO | Core 6.x, `espressif32` platform 6.11.0 |
| Dashboard assets | Node.js + npm (`three` is installed locally) |
| ESP32 board | ESP32-S3-DevKitC-1 |
| Optional | `pyserial` (for the hardware-in-the-loop mock position generator) |

Windows: install [MSYS2](https://www.msys2.org/) for `g++` (the build script also
finds it automatically at `C:\msys64\ucrt64\bin\g++.exe`), or use the lighter
self-contained [w64devkit](https://github.com/skeeto/w64devkit/releases) — a
portable g++ 16 toolchain with no installer, just extract it and point `CXX` at
`w64devkit\bin\g++.exe`. PlatformIO native tests additionally require the
compiler's `bin` folder on `PATH`; the Indonesian quick-start shows the exact
PowerShell command. All commands below are Windows-friendly; serial ports are
`COM3`, `COM4`, `COM5`, ….

## 5. Quick start (Windows PowerShell)

For a complete Indonesian setup guide covering the simulator, dashboard,
tests, ESP32 upload, and mock UWB, see
[docs/QUICKSTART_ID.md](docs/QUICKSTART_ID.md).

The shortest path to a hardware-free demo is:

```powershell
# Run this from the repository root (the folder containing platformio.ini).
python -m venv .venv
.\.venv\Scripts\Activate.ps1

python -m pip install -r simulator/requirements.txt
python simulator/main.py
```

The first run compiles the navigation core into a shared library automatically.
The simulator window opens on scenario 1.

Rebuild the shared core explicitly (after changing anything under
`navigation_core/`) with:

```powershell
python scripts/build_native_core.py --force
```

The build compiles to a unique temporary name before replacing the artifact.
On Windows the binding loads an immutable copy identified by its content hash,
so an active simulator/dashboard does not lock the build output. Existing
sessions keep their loaded implementation; create a new session after rebuilding.

See [audit software 24 November 2026](docs/AUDIT_2026-11-24.md) for tested
evidence, fixes, active bench overrides, and hardware commissioning limits.

### Install all development dependencies

```powershell
python -m pip install -r dashboard\requirements.txt
python -m pip install platformio
npm install --prefix dashboard
```

### Run the tests

```powershell
python scripts\validate_config.py
python scripts\benchmark_navigation.py --iterations 500
python -m unittest dashboard.test_models
python simulator\main.py --headless --all
pio test -e native
```

`benchmark_navigation.py` checks every start/destination pair against an
independent Bellman-Ford oracle, then reports median, p95, p99, worst-case, and
throughput for the public C ABI. The timing includes graph JSON parsing; the
firmware's already-loaded graph reports its faster pure-planning time through
telemetry `plan_time_us`.

### Build and flash the firmware

```powershell
pio run -e esp32-s3-devkitc-1
pio device list
pio run -e esp32-s3-devkitc-1 --target upload --upload-port COM5
pio device monitor --port COM5 --baud 115200
```

Replace `COM5` with the port reported by `pio device list`. Firmware upload and
motor operation require the physical board; the simulator and dashboard
SIMULATION mode do not.

## 6. Running the simulator

```bat
python simulator/main.py                    :: interactive, scenario 1
python simulator/main.py --scenario 5       :: start on scenario 5
python simulator/main.py --list             :: list the 14 scenarios
python simulator/main.py --speed 2          :: 2x time scale
python simulator/main.py --headless --all   :: run every scenario, print a table
python simulator/main.py --headless --all --json results/sweep.json
```

### Choose any destination

```bat
python simulator/main.py --list-nodes                        :: show node names
python simulator/main.py --destination 4                     :: by node id
python simulator/main.py --destination produk-susu            :: by node name
python simulator/main.py --destination-at 9.0 5.5            :: nearest node to a point
python simulator/main.py --start-at 9.5 5.8 --destination 1  :: custom start and destination
```

Nodes in `config/graph.json` carry an optional `name` (`masuk`, `kasir`,
`produk-susu`, `parkir`, ...), which is accepted case-insensitively. An unknown
name fails with the list of known names instead of silently using the default.

Interactively, **left-click anywhere on the map** to retarget the trolley: the
nearest graph node becomes the destination and the route is replanned on the spot.
Hovering shows which node a click will pick (magenta ring). A click further than
`max_pick_distance_m` (1.5 m) from every node is refused with a reason, so an
empty corner cannot silently target a node metres away.

Keyboard controls (also shown in the status panel):

| Key | Action | Key | Action |
|---|---|---|---|
| `1`–`9` | switch scenario | `SPACE` | run / pause |
| **left-click map** | set destination to the nearest node | **right-click** | start / resume |
| **middle-click** | cancel navigation | | |
| `Z` / `X` | previous / next destination node | `ENTER` | start / resume navigation |
| `R` | reset the run | `P` | force a replan |
| `N` | toggle UWB noise | `D` | toggle UWB dropout |
| `J` | inject a position jump | `I` | toggle invalid samples |
| `Q` | toggle low quality | `F` | toggle frozen position |
| `E` | emergency stop | `C` | clear E-stop (does **not** resume) |
| `G` | toggle node labels | `T` | toggle trajectory |
| `H` | toggle debug overlay | `ESC` | quit |

`C` deliberately only clears the emergency stop: motion resumes exclusively via
`ENTER`, which re-validates the position and the route first.

Each run writes `logs/<scenario>_runNNN_<timestamp>.csv` and
`results/<scenario>_runNNN_<timestamp>_summary.json`.

## Control-station dashboard

The Pygame simulator remains the reference simulation UI.  A separate local
browser dashboard provides the operator-facing control station without
duplicating the simulator or the navigation core:

```bat
python -m venv .venv
.venv\Scripts\activate
python -m pip install -r dashboard\requirements.txt
npm install --prefix dashboard
python dashboard\main.py
```

Open <http://127.0.0.1:8000>. The Three.js dependency is served locally, so the
running control station never loads a CDN. Start in **SIMULATION** mode for map/graph and
obstacle editing.  Hardware mode is deliberately opt-in: choose a COM port and
connect it before commands can be sent.  The dashboard speaks newline-delimited
JSON protocol version 1 over USB serial and writes received hardware telemetry
to `logs/hardware_YYYYMMDD_HHMMSS.jsonl`.

For a reproducible physical-hardware record that is separate from simulator
output, use [hardware_logs/README.md](hardware_logs/README.md). Its serial
recorder preserves raw ESP32 output alongside timestamped JSON packets, and its
auditor produces a Markdown/JSON diagnosis of UWB/navigation, AS5600/PID, and
control-loop health for each bench session.

Keyboard teleoperation is W/S (forward/reverse), A/D (turn), Q/E (pivot), and
Space (latched emergency stop).  A held key sends a 10 Hz heartbeat; firmware
stops manual motion when that heartbeat expires.  Releasing all keys sends a
zero command.  The dashboard does not invent encoder, PID, odometry, or UWB
values: fields remain `N/A` until a firmware telemetry packet supplies them.

### Wi-Fi/LAN dashboard control

Double-click `START_DASHBOARD_LAN.bat`. It checks the Python/Three.js
dependencies, requests a one-time LocalSubnet firewall rule when needed, starts
the FastAPI dashboard on port 8000, and embeds an MQTT broker on port 1883.
Open `http://<laptop-LAN-IP>:8000` from any device on the same network. The
firmware accepts the versioned dashboard protocol over MQTT, while the 350 ms
manual heartbeat and latched E-stop remain enforced on the ESP32. USB remains
available as a fallback transport and for flashing. Node-RED is optional; see
[MQTT / Node-RED setup](docs/mqtt_nodered.md).

The default view is a Three.js engineering scene with orbit/reset controls,
route/graph overlays and a telemetry-driven trolley. The procedural trolley
model defaults to the 0.465 x 0.260 x 0.510 m reference dimensions and can be
resized under **SETUP > TROLLEY 3D**. It follows the accepted navigation/odometry
pose and rolls its four wheels as that pose moves; in hardware mode without a
valid pose it is shown transparently at the parking node as a visual preview.
Click a rack, then use
**MOVE**, **RESIZE**, or **ROTATE** on the 3D transform gizmo. The **SETUP**
inspector supports exact X/Y position, dimensions, rotation, attenuation,
product mapping, add, and delete operations. Rack elevation is derived from its
height so the rack always rests on the floor. Switch to **FLOOR PLAN** to draw a
new rack by dragging empty space, drag a rack to move it, or drag its highlighted
corner handle to resize it.

Room width, depth, and height can also be changed under **SETUP**. The 3D ruler,
camera framing, and navigation-node grid follow those dimensions automatically;
**RESET & AUTO-FIT** can apply the same layout without resizing. Whole node rows
shift together when needed to avoid racks. A resize is rejected only when an
existing rotated rack cannot fit inside the new room. Route preview excludes
graph edges intersecting rotated racks. Runtime
scene changes are stored in `config/dashboard_scene.json`; room width/depth are
stored in `config/map.json` and the matching graph metadata. The supplied
`scene.example.json` is not overwritten. Firmware still embeds its development
graph/navigation configuration at build time, so rebuild and verify firmware
after intentionally changing the hardware map.

In dashboard **SIMULATION** mode, `START NODE` defaults to the entry/`masuk`
node. Press **START SIMULATION** to animate the visual trolley along the current
Dijkstra preview; the same button stops it while preserving its current visual
position. **SETUP > TROLLEY 3D** can override the visual start with an X/Y
coordinate or restore node `masuk`. In **HARDWARE** mode the action changes back
to **SEND TO TROLLEY**: only the destination is sent, and the 3D trolley follows
received telemetry rather than the browser animation.

## 7. Running the scenarios

All fourteen scenarios are deterministic for the configured seed
(`config/simulator.json → simulation.random_seed`).

```bat
python scripts/run_simulator.py --scenario 1  --headless
python scripts/run_simulator.py --scenario 6  --headless
python scripts/run_simulator.py --all --headless --json results/sweep.json
```

| # | Scenario | Demonstrates |
|---|---|---|
| 1 | `scenario_01_basic_navigation` | baseline route with a clean signal |
| 2 | `scenario_02_long_route` | longest route across the market |
| 3 | `scenario_03_multiple_turns` | corner slowdown and repeated turns |
| 4 | `scenario_04_moderate_uwb_noise` | noise σ = 0.10 m |
| 5 | `scenario_05_high_uwb_noise` | noise σ = 0.20 m |
| 6 | `scenario_06_position_dropout` | 2 s dropout → `POSITION_LOST` → recovery |
| 7 | `scenario_07_low_quality_position` | quality below threshold |
| 8 | `scenario_08_position_jump` | 1.5 m measurement jump → replan |
| 9 | `scenario_09_route_deviation` | physical displacement → replan |
| 10 | `scenario_10_destination_change` | destination changed mid-route |
| 11 | `scenario_11_unreachable_destination` | no route → `ERROR`, motors stopped |
| 12 | `scenario_12_emergency_stop` | E-stop, then safe recovery |
| 13 | `scenario_13_invalid_samples` | `valid=false` samples rejected for 4 s |
| 14 | `scenario_14_frozen_position` | frozen UWB output treated as stale data |

## 8. Building and uploading the ESP32-S3 firmware

```bat
pio run                              :: build (env: esp32-s3-devkitc-1)
pio run -e esp32-s3-devkitc-1-mock   :: build with mock/Serial position input
pio run --target upload              :: flash
pio device monitor                   :: serial console at 115200 baud
pio run --target clean
```

Compile-tested on 9 December 2026: ordinary and mock profiles use 138,944 bytes
RAM (42.4%) and 988,853 bytes flash (15.1% of 6,553,600). The earlier commissioning
profile uses 85,356 bytes RAM (26.0%) and 576,565 bytes flash (8.8%). Profile
feature flags differ; these sizes do not establish physical hardware readiness.

## 9. Testing with mock UWB data

The firmware accepts the documented position JSON on the console UART. Generate
it on the PC and send it over USB serial:

```bat
:: generate a route-following stream with noise and dropouts
python scripts/generate_mock_position.py --port COM5 --trajectory route ^
    --noise 0.10 --dropout 0.05 --invalid 0.02

:: replay a trajectory recorded by the simulator
python scripts/generate_mock_position.py --port COM5 --trajectory csv ^
    --csv logs/scenario_01_run001_2026-10-03_10-00-00.csv

:: preview the stream without a serial port
python scripts/generate_mock_position.py --dry-run --duration 2
```

Then, in `pio device monitor`:

```text
CMD:destination 11
CMD:start
CMD:status
```

Available console commands: `help`, `status`, `graph`, `route`, `position`,
`destination <n>`, `start`, `stop`, `cancel`, `estop`, `clear_estop`, `replan`,
`debug on|off`.

## 10. ESP32-S3 pin assumptions

Configured in [`firmware/include/pin_config.hpp`](firmware/include/pin_config.hpp):

| Signal | GPIO | Notes |
|---|---|---|
| Left TB6600 STEP / DIR / ENABLE | 7 / 15 / 16 | side mapping corrected after reversed-turn report |
| Right TB6600 STEP / DIR / ENABLE | 4 / 5 / 6 | side mapping corrected after reversed-turn report |
| Status LED | 2 | optional |
| UWB UART RX / TX | 43 / 44 | UART1, reserved for real integration |
| Left AS5600 SDA / SCL | 8 / 9 | I2C controller 0, address 0x36 |
| Right AS5600 SDA / SCL | 17 / 18 | I2C controller 1, address 0x36 |

Pins avoid the ESP32-S3 flash/PSRAM (26–32) and native-USB (19/20) pins.

## 11. Configuration parameters

| File | Purpose |
|---|---|
| [`config/map.json`](config/map.json) | map id/version, frame, dimensions |
| [`config/graph.json`](config/graph.json) | nodes, edges, node types |
| [`config/navigation.json`](config/navigation.json) | all navigation tuning |
| [`config/simulator.json`](config/simulator.json) | window, physics, sensor model, logging |

Key navigation parameters:

| Parameter | Default | Meaning |
|---|---|---|
| `position.minimum_quality` | 0.60 | reject samples below this quality |
| `position.source` | `real_uwb` | `real_uwb`, `external_mock_uwb`, or `encoder_odometry` |
| `position.timeout_ms` | 750 | stop the trolley after this without a valid position |
| `position.heading_min_displacement_m` | 0.50 | baseline before a position-derived heading correction |
| `path.max_graph_snap_distance_m` | 1.5 | furthest distance to snap a position onto the graph |
| `path.replan_max_graph_snap_distance_m` | 2.5 | wider snap radius used when replanning |
| `path.waypoint_tolerance_m` | 0.20 | waypoint acceptance radius |
| `path.destination_tolerance_m` | 0.15 | destination acceptance radius |
| `path.max_cross_track_error_m` | 0.40 | soft deviation limit |
| `path.replan_cross_track_error_m` | 0.60 | deviation that triggers a replan |
| `path.route_deviation_confirm_ms` | 500 | confirmation window before replanning |
| `path.replan_cooldown_ms` | 1000 | minimum interval between replans |
| `motion.max_linear_speed_mps` | 0.50 | configured ceiling; physical operating speed is not verified |
| `motion.rotate_in_place_threshold_deg` | 55 | heading error that switches to spin-in-place |
| `motion.max_angular_speed_radps` | 2.2 | yaw-rate ceiling; the dominant corner-tracking limit |
| `motion.heading_deadband_deg` | 5.0 | taper the angular command inside this error (straight-line stability) |
| `motion.max_motor_command_change_per_s` | 6.0 | wheel-command slew limit (0 disables) |
| `path.destination_slowdown_distance_m` | 0.60 | final-approach speed taper |
| `drive_kind` | `stepper` | `stepper` (TB6600 STEP/DIR) or `pwm_h_bridge` |
| `stepper.microsteps` | 16 (placeholder) | must match the final TB6600 DIP setting |
| `robot.wheel_base_m` | 0.42 | distance between the driven wheels |
| `robot.wheel_radius_m` | 0.0635 | 5-inch wheel diameter (0.127 m) |
| `robot.max_wheel_speed_mps` | 0.70 | wheel speed needed for max cruise + max turn |
| `control.navigation_rate_hz` | 20 | control loop rate |
| `control.wheel_rate_hz` | 100 | AS5600 and wheel velocity PID rate |
| `wheel_velocity_control.*` | provisional | bounded left/right feedback gains and fault limits |
| `encoders.*` | provisional | AS5600 direction, ratio, filtering, and health limits |

For a dashboard hardware mission, put the trolley at the selected **START
NODE**, enter its actual physical heading in Setup, and send the mission. The
dashboard first rebases odometry to that node and waits for encoder telemetry
to confirm the reset. In `encoder_odometry` mode the 3D trolley follows the
measured odometry pose. In `real_uwb` mode the same pose drives navigation, but
a fresh UWB fix must agree within 0.50 m; disagreement or sensor loss produces
a protective FAULT_STOP. Operator E-stop remains a separate explicit latch.
The UWB fix cannot identify which of two disagreeing sensors is wrong.
See [docs/data_contract.md](docs/data_contract.md) for telemetry and recovery.
The firmware graph is embedded at build time; after changing graph coordinates
or edges in the dashboard, rebuild and flash firmware before using a hardware
mission so its route matches the web preview.

Validate every file (including cross-file consistency) with:

```bat
python scripts/validate_config.py
```

## 12. UWB integration contract

The navigation system consumes **processed positions**, never raw ranging values.
The positioning subsystem (UWB ranging + EKF) must publish:

```json
{
  "schema_version": 1,
  "trolley_id": "TROLLEY_01",
  "frame_id": "smart_market_map",
  "timestamp_ms": 123456,
  "position": { "x_m": 3.42, "y_m": 5.11 },
  "quality": 0.96,
  "valid": true
}
```

Coordinate frame: origin at the **bottom-left** corner of the market map,
`X+` right, `Y+` up, units in **meters**, angles counter-clockwise from `+X`.
Samples are rejected when `valid == false`, the frame or schema version differs,
a coordinate is NaN/infinite, the timestamp is missing or stale, the quality is
below `minimum_quality`, or the position is far outside the map. Full details:
[docs/data_contract.md](docs/data_contract.md) and
[docs/integration.md](docs/integration.md).

## 13. Destination integration contract

Development sources: a serial command (`CMD:destination 11`), the simulator, or
a hardcoded test destination. Later: the Smart Market backend.

```text
GET  /map                  map metadata (id, version, frame, dimensions)
GET  /graph                navigation graph (nodes + edges)
GET  /destination          current destination request for a trolley
POST /navigation/status    telemetry as published by the trolley
```

See [docs/integration.md](docs/integration.md) for example payloads. The
simulator and firmware work entirely without a server.

## 14. Tests

```bat
pio test -e native                     :: all C++ suites (unit + integration)
pio test -e native -f test_graph_dijkstra    :: one suite
python scripts/validate_config.py      :: configuration validation
python simulator/main.py --headless --all   :: all scenarios
python scripts/generate_route_fixtures.py --check
python scripts/generate_test_data.py --check
python scripts/generate_reference_results.py --check
```

| Suite | Covers |
|---|---|
| `test_graph_dijkstra` | graph construction/validation, Dijkstra correctness, nearest node, cross-track |
| `test_geometry_pid_drive` | angle maths, point-to-segment, PID (saturation, anti-windup, dt guards), differential drive |
| `test_waypoint_fsm` | waypoint progression, heading estimation, deviation monitor, FSM transitions, JSON contract, telemetry |
| `test_command_parser` | console command parsing, shared route fixtures |
| `test_integration` | full pipeline with a plant in the loop: arrival, position loss, E-stop, destination change, unreachable destination, deviation replan |
| `test_encoder_odometry` | AS5600 wrap/inversion/ratio/health, wheel PID fault response, differential odometry, explicit heading |

## 15. Known hardware assumptions

* ESP32-S3-DevKitC-1, Arduino framework, C++17, PlatformIO.
* Two TB6600-class STEP/DIR/ENABLE drivers for the selected NEMA23 motors.
* Two driven wheels, differential drive. Wheel geometry remains a configuration
  placeholder until mechanically measured.
* Actuator selected by `drive_kind` in `config/navigation.json`: **`"stepper"`**
  (TB6600 step/dir, the default) or `"pwm_h_bridge"` (legacy DC-driver option).
  Stepper control exposes STEP-rate/RPM conversion, an acceleration
  profile, exact position in steps/revolutions, direction and bench commands
  (`CMD:rpm`, `CMD:move`, `CMD:zero`, `CMD:stepper`).
* Two AS5600 encoders, separate I2C buses, wheel RPM PID, and encoder odometry
  are implemented and compile-tested. Their pins, magnet alignment, direction,
  filtering, PID gains, and performance still require wheels-raised and floor
  validation. Firmware stops rather than falling back to open loop on an
  encoder/control initialization failure.
* Small runtime configuration is persisted in NVS with schema version, CRC,
  revision, and last-known-good fallback. Map/graph persistence in LittleFS is
  not yet implemented.
* The UWB/EKF subsystem is external and provides `(x, y, quality, valid)`.

## 16. Documentation

| Document | Contents |
|---|---|
| [docs/QUICKSTART_ID.md](docs/QUICKSTART_ID.md) | panduan instalasi dan cara menjalankan proyek di Windows (Bahasa Indonesia) |
| [docs/architecture.md](docs/architecture.md) | layering, task layout, state machine, data flow |
| [docs/navigation_algorithm.md](docs/navigation_algorithm.md) | graph model, Dijkstra, follower, PID, equations |
| [docs/coordinate_system.md](docs/coordinate_system.md) | frame, units, angle conventions |
| [docs/data_contract.md](docs/data_contract.md) | position and telemetry schemas, validation rules |
| [docs/esp32_firmware.md](docs/esp32_firmware.md) | firmware structure, pins, tasks, commands, flashing |
| [docs/simulator.md](docs/simulator.md) | simulator usage, scenarios, metrics, logging |
| [docs/testing.md](docs/testing.md) | test suites, fixtures, how to add tests |
| [docs/integration.md](docs/integration.md) | UWB and backend interfaces, what to change at integration |
| [docs/troubleshooting.md](docs/troubleshooting.md) | common failures and fixes (simulator, tests, firmware, stepper, configuration, scripts) |
| [docs/MOTOR_SIZING.md](docs/MOTOR_SIZING.md) | torque, speed, step frequency, transmission recommendation |
| [docs/HARDWARE_WIRING.md](docs/HARDWARE_WIRING.md) | provisional GPIO and safe wiring workflow |
| [docs/POWER_DISTRIBUTION.md](docs/POWER_DISTRIBUTION.md) | supply, protection, and battery sizing |
| [docs/HARDWARE_SAFETY.md](docs/HARDWARE_SAFETY.md) | independent E-stop and commissioning limits |
| [docs/TEST_PLAN.md](docs/TEST_PLAN.md) | staged software and physical experiments |
| [docs/CONTROL_VALIDATION.md](docs/CONTROL_VALIDATION.md) | PID and odometry measurement method |
| [docs/IMPLEMENTATION_PROGRESS.md](docs/IMPLEMENTATION_PROGRESS.md) | evidence-based completion checklist |

## 17. Troubleshooting

Something not working? [docs/troubleshooting.md](docs/troubleshooting.md) covers,
by symptom: the simulator refusing to start, `navcore.dll` build failures, a
trolley that circles or weaves, constant replanning, corner overshoot, stale
fixtures, C++ test discovery, ESP32 upload and watchdog resets, stepper motors
that buzz without turning or lose steps, and configuration validation errors.

Quick self-checks:

```bat
python scripts/validate_config.py                    :: configuration is valid
python simulator/main.py --headless --all            :: every scenario still passes
pio test -e native                                   :: all C++ suites pass
python scripts/generate_reference_results.py --check  :: documented results match a real run
```

## 18. Project status

Implemented and software-tested: navigation core, Dijkstra, waypoint tracking, PID,
differential drive, navigation FSM, replanning, position-loss safety, emergency
stop, telemetry, console commands, ESP32-S3 firmware, mock and real position
provider abstraction, desktop simulator, UWB fault simulation, metrics, CSV/JSON
export, native unit/integration tests (148 passing), and builds for the ordinary,
mock, closed-loop-check and commissioning firmware environments. The current
[full-system audit](docs/FINAL_VALIDATION_REPORT.md) records 18 successful
encoder-simulation product-route runs and a separate disturbed-clearance failure.

Hardware-dependent: independent shaft/encoder verification, driver polarity,
wheel geometry calibration, actual clearance and repeated floor navigation.
Existing right-feedback inconsistencies remain unresolved; the recorded milk
route did not complete. Do not infer hardware readiness from compilation.

Future external integration: the real UWB/EKF provider
(`RealPositionProvider` in `firmware/include/position_provider.hpp`, already
wired to UART1) and the Smart Market backend.


## Calibration Center (separate operator page)

The main dashboard UI is preserved. Open `http://127.0.0.1:8000/calibration`
directly after `python dashboard/main.py`. The dedicated page provides shared-C++
engineering calculations, explicitly labelled ideal simulation, bounded encoder
hardware tests, geometry read-back/application, PID gains, NVS save and research
exports. Read [the calibration guide](docs/CALIBRATION_GUIDE.md) before physical use.
The USB `esp32-s3-commissioning` profile enables encoder feedback, watchdog and
NVS without private bench overrides. No hardware verification is implied by a build.
See [current limitations](docs/SAFETY_AND_COMMISSIONING.md) and
[test evidence](docs/TEST_RESULTS.md); the full master-request scope is not yet complete.
