# Calibration implementation evidence — 2026-12-02

This is software evidence only. No firmware was uploaded and no trolley motion,
NVS power-cycle test, oscilloscope timing capture or physical external-angle
measurement was performed by this session.

## Automated and browser evidence

| Check | Observed result |
|---|---|
| `python scripts/validate_config.py` | Configuration validation passed |
| `pio test -e native` with MSYS2 compiler on PATH | 134 native test cases passed |
| `python -m unittest discover -s dashboard -p 'test_*.py'` | 42 passed, including calibration math, simulation, input rejection, batch provenance, complete geometry validation and separate-page/hardware-mode gating |
| `python -m unittest simulator.test_metrics` | 3 passed |
| `node --test dashboard/test_controls.cjs` | 3 existing main-dashboard keyboard safety checks passed |
| `node --check dashboard/static/calibration.js` | Syntax check passed |
| `python simulator/main.py --headless --all` | 14/14 scenario expectations met |
| Browser, `/calibration` | Loaded with shared-core 90-degree result of +/-2646 pulses; simulated move completed; batch next-step selection worked; an actual 45-degree simulation report was saved and correctly excluded from external hardware statistics |

The scenario suite's behavioural expectations are distinct from quality
benchmarks. Scenario 08 (position jump) arrived but its benchmark reported FAIL.
Scenarios 06, 07, 09, 10 and 14 reported WARNING. Scenario 11 intentionally reached
ERROR for an unreachable destination; that met its expectation. These are not
14 perfect navigation-quality scores.

The first native invocation failed because `gcc/g++` were absent from PATH.
Tests were rerun with:

```powershell
$env:PATH = 'C:\msys64\ucrt64\bin;' + $env:PATH
pio test -e native
```

Final firmware rebuild: all four profiles below succeeded after the calibration
output limiter and travel-bound checks. Commissioning image used 56,124 bytes
RAM (17.1%) and 522,593 bytes flash (8.0%). No upload was performed.

Build profiles exercised: `esp32-s3-devkitc-1`, `esp32-s3-devkitc-1-mock`,
`esp32-s3-closed-loop-check`, and `esp32-s3-commissioning`. The ordinary and mock
profiles inherit local bench overrides. Successful compilation does not mean
encoders/watchdog/NVS are active; use the commissioning profile and device
configuration capabilities to distinguish them.

## Change inventory

New implementation files:

- `navigation_core/include/navigation/calibration.hpp`
- `navigation_core/src/calibration.cpp`, `calibration_api.cpp`
- `dashboard/calibration.py`, `dashboard/test_calibration.py`
- `dashboard/static/calibration.html`, `calibration.css`, `calibration.js`
- `tests/test_calibration/test_main.cpp`
- Geometry, mathematics, motion, calibration, encoder, PID, safety and test
  guides in `docs/`.

Updated integration points:

- Core configuration, C ABI declarations, differential-drive saturation,
  odometry and navigation geometry application.
- Firmware wheel control, serial parser, telemetry, NVS store, AS5600 validation,
  task/buffer sizing, embedded defaults and command dispatch.
- `config/navigation.json`, `config/simulator.json`, simulator physics defaults,
  geometry ingestion and rear-axle rendering.
- Dashboard backend routes and serial queued-command expiry.
- `platformio.ini`, `README.md`, `docs/data_contract.md`.

There were many pre-existing modified/untracked files when work started. They
were preserved. In particular, current Git differences in the main dashboard
`index.html`, `app.js` and `styles.css` include prior user work. The temporary
Calibration Center link added during development was removed at the user's
request; no final calibration UI changes remain in those three files.

## Remaining scope and validation

This implements a working bounded calibration foundation, not every feature of
the master prompt. See `SAFETY_AND_COMMISSIONING.md` for unfinished runtime
electrical configuration, full PID lab, signed commanded-position tracking,
absolute-heading commands and route-level swept-footprint enforcement.
Software-only footprint collision utilities do not certify actual floor clearance.
Physical dimensions, motor supply/current, DIP switches, GPIO/enable polarity,
sensor alignment, wheel slip, loaded behaviour and external angular accuracy
remain unverified. NVS recovery/read-back logic is compile-tested, not power-cut
or reboot verified on hardware.

## Full-system audit rerun — 9 December 2026

This section supersedes counts above for the current dirty working tree on
`audit/full-system-2026-12-09`. Earlier evidence is preserved as history.
No physical serial connection, motor command, upload or NVS write was performed.
Recorder unit-test output uses a temporary stub session, not a new hardware run.

| Check actually run | Result |
|---|---|
| `python scripts/validate_config.py` | PASS: 12 nodes, 14 edges, destinations 10/11, 3 obstacles, .50 m/s ceiling |
| `pio test -e native` with MSYS2 compiler PATH | PASS: 146/146 cases, 10 suites |
| Dashboard unittest discovery before fix | FAIL: 3/50 tests, encoder-mode movement/corridor failures |
| Dashboard unittest discovery after fix | PASS: 50/50 |
| `python -m unittest simulator.test_navigation` | PASS: 2 methods; 18 baseline route subcases and one protective-stop case |
| `python -m unittest simulator.test_metrics scripts.test_journal_logging` | PASS: 6 cases |
| `python scripts/test_manual_control.py` | PASS: 12 reversals, 40 rapid packets, right tracking latch/recovery, stop/stall/reset, encoder recovery, calibration |
| `python scripts/test_as5600_driver.py` | PASS: reads, timestamps, bus errors, short reads, magnet warnings |
| Node controls/route-preview/websocket tests | PASS: 14/14 |
| Native library `--verify` | PASS: provenance current |
| Route fixtures `--check` | PASS: current |
| `benchmark_navigation.py --iterations 100` | PASS: all 144 pairs agree with oracle; 14,400 queries |
| Legacy simulator `--headless --all --no-log` | 14/14 behavioral expectations met; quality caveats below |
| Normal/mock/closed-loop-check/commissioning firmware builds | PASS: 4/4; no compiler warning/error matches in captured output |
| `git diff --check` | PASS: no whitespace defects; Git emitted existing LF/CRLF conversion notices |

Commissioning build: RAM 85,356/327,680 bytes (26.0%); flash
576,565/6,553,600 bytes (8.8%). Other profiles also built successfully.
This is compile evidence, not deployment or physical capability evidence.

Legacy scenario 08 arrived but its quality benchmark is FAIL; 06/07/09/10
are WARNING. Scenario 11 intentionally ends ERROR for an unreachable target
and meets its behavioral expectation. Legacy arrival errors were roughly
.10–.17 m, so that suite does not establish the .05 m ideal-executor target.

New baseline tests cover both configured product destinations from entry node1,
headings 0, pi/2 and pi-.01, sensor polarity/resolution/ratio variants and the
actual footprint scene. Every run asserts ARRIVED, ground-truth final error
<=.05 m, odometry/plant discrepancy <=.01 m and zero final commands. Seed
variation in this baseline does not imply wheel-noise coverage: noise is tested
separately. The plant retains its existing lag and 3% right gain mismatch.

The seeded wheel disturbance test (seed91, .001 m/s) correctly stops with
`static footprint collision` on the node11 route. That safety assertion passes;
**disturbed-route completion is FAIL**. No protection was weakened to pass it.

The first new-test invocation used a nonexistent `status_json` helper; corrected
to the existing `telemetry_json`, then rerun. An early attempt to load the two
standalone firmware harness scripts through unittest had import errors; both
were subsequently executed through their supported direct-script entry points
and passed. Neither invocation mistake was counted as a passing test.

Existing hardware evidence was read only. Physical accuracy, right feedback
repair, real UWB floor integration, stopping distance and full-system reliability
remain NOT VERIFIED/BLOCKED. See [final validation](FINAL_VALIDATION_REPORT.md).

## Encoder reference audit rerun — 9 December 2026

The operator's working standalone sketch was compared directly with the reader,
tracker, wheel-control snapshot and firmware telemetry. Fresh acquisition is now
separate from the last accepted control sample; completed magnet-warning reads
are not counted as bus failures; rejected raw inputs invalidate previous health
without changing position. See [the detailed reference audit](ENCODER_REFERENCE_AUDIT_2026-12-09.md).

- Native PlatformIO: **148/148 passed**, including full forward/reverse turns at
  10/20ms and invalid-raw health rejection.
- AS5600 host driver harness: passed new acquisition/tracking, magnet-warning,
  bus error, short read and stopped-reset regressions.
- Firmware manual-control host harness: passed, including ten seconds at .5m/s
  with synthetic feedback and existing fault/latch regressions.
- Dashboard: **50/50 passed** with rebuilt native library.
- Simulator: **5/5 test methods passed**, including the existing eighteen route
  subcases and protective-stop regression; that stop is not route-completion PASS.
- Native library provenance verification: passed.
- Configuration validator: passed. No encoder polarity, pin, gain or timeout
  was changed in this reference audit.

Build and deployment evidence is recorded in the reference audit. No new motor
movement was performed; these changes do not verify or repair the previously
recorded healthy left raw-angle reversal by themselves.
