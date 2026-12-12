# System audit — 9 December 2026

This audit covers the local dirty working tree on branch
`audit/full-system-2026-12-09`. Pre-existing changes were preserved. No commit,
upload, NVS write or physical motor command was made. A parent Git revision
does not identify all files in this working tree.

## Findings in severity order

1. **Physical blocker:** right encoder motion disagrees with forward commands.
   Acquisition health does not establish shaft-angle accuracy. Existing milk-route
   evidence failed; physical root cause still needs synchronized external measurement.
2. **Software defect fixed:** simulator raw counts ignored sensor inversion, ratio
   and configured resolution. Shared tracking then interpreted the forward left
   wheel as reversing. Three existing dashboard tests reproduced the failure.
3. **Clearance failure reproduced:** a disturbed node-11 route exhausts footprint
   clearance. Commands stop, but successful disturbed navigation is not established.
4. **Documentation corrected:** README had superseded channels, .32 m track,
   .60 m/s ceiling and automatic E-stop wording; the data contract also had old
   fault-latch wording.
5. **Unfinished evidence:** real UWB integration, full stop-event records, physical
   accuracy, loaded operation and long-duration timing are not established.

## Inspected boundaries

| Layer | Inspected files and evidence |
|---|---|
| Guides | AGENTS, README, architecture, data_contract, current calibration, motion, manual-lock and hardware-bench reports |
| Config | platformio.ini; map, graph, navigation, simulator, navigation_scene JSON; app_context.cpp |
| Public/shared interfaces | c_api.h/cpp, navigation_fsm.hpp/cpp, native_core.py |
| Planning/control | graph.cpp, dijkstra.cpp, motion_executor.cpp, path_follower.cpp, differential_drive.cpp, pid.cpp, stepper.cpp |
| Measurement | wheel_encoder.cpp, odometry.cpp, calibration.cpp |
| Firmware | main.cpp, wheel_control.cpp, as5600_encoder.cpp/hpp, stepper_driver.cpp, serial_protocol.cpp, telemetry.cpp, network_position_provider.cpp, config_store.cpp |
| Settings | app_config.hpp, pin_config.hpp, device capabilities in recorded runs |
| Dashboard | main.py, models.py, serial_bridge.py, mqtt_bridge.py, app.js, control/route/websocket tests |
| Simulator | simulation.py, trolley.py, config.py, scenario.py, metric regressions |
| Tooling | validator, native build/provenance, route oracle, recorder/auditor, host AS5600/manual harnesses |
| Hardware logs | initialization verified.json, milk-route result/CSV, physical-motion trace, measured-turn window_analysis.json, manual-lock evidence |

This is a targeted audit with regression evidence, not exhaustive line-by-line,
electrical or concurrent-interleaving verification.

## Authority, units and consistency

Navigation/geometry live in navigation.json, coordinates in graph.json, frame and
room in map.json. Firmware embeds JSON using linked symbols. Runtime NVS overlays
can change effective values: read device config.get before comparing runs.

| Parameter | Current setting / source | Qualification |
|---|---|---|
| Diameter/radius | .127 / .0635 m | effective diameters need external rolling measurement |
| Driven track | .42 m | .41 m chassis wheelbase and .32 m caster track are different dimensions |
| Motor pulses | 200 full steps ×16 =3200/revolution | physical TB6600 DIP/current not verified |
| Encoder | 4096 counts, 1:1 ratio; left inverted/right normal | right physical transfer unresolved |
| Motor DIR | left inverted/right normal | distinct from logical wheel or encoder sign |
| Velocity | .50 m/s ceiling, .10 m/s execution commissioning | ceiling is not physical speed certification |
| Accel/decel | .35 m/s² motion/execution | STEP ramp further bounds attainable references |
| Tolerances | legacy .20/.15 m; executor .03 m/.035 rad | different execution modes |
| Rates | navigation 20, wheel 100, telemetry 2 Hz | firmware periods also compile-time; arbitrary rate editing unsupported |
| Timeouts | UWB 750, encoder 100, manual 350 ms | encoder ambiguity also demands <50 ms gaps at max 600 RPM |
| Map | 9×6 m, 12 nodes; horizontal 2.4/vertical 1.8 m spacing | no one-metre grid assumption |
| Frame | smart_market_map, bottom-left, metres, +X right/+Y up, yaw CCW | render transforms must preserve external contract |

Configured initial pose (.8,.9,0) differs from entry node 1 (.9,1.2).
Hardware requires explicit initialization; defaults are not measured START.
Geometry measurement flags remain false for important footprint/offset dimensions.
No geometry, PID, pin or protection constants were changed in this audit.

Wheel task owns feedback/PID/odometry, navigation owns planning, and a timer ISR
owns STEP timing. AS5600s use independent I2C controllers at address 0x36.
UWB applies bounded x/y corrections while heading remains encoder-derived.
NVS has schema/CRC/backup/read-back code; power-cut behavior was not tested.
The physical milk capture reports encoders/watchdog enabled but NVS disabled.
Private flags can change capabilities; commissioning builds ignore those overrides.

Logging, mutex contention and blocking network work still need timing measurements.
Dijkstra has static scratch memory; dashboard preview/simulation use a common
native planner lock. Other C ABI callers must serialize planning too.
Full stop-event snapshots with previous state, command age and all sensor/
communication/watchdog states remain incomplete.

See [final validation](FINAL_VALIDATION_REPORT.md) for acceptance status.
