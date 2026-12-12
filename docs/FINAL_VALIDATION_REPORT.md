# Final validation — 9 December 2026

The confirmed simulator sensor-generation defect is fixed. Baseline product
routes now complete in the added regression matrix. Full physical-system
acceptance remains **NOT VERIFIED**: right feedback needs external measurement
and one disturbed simulated route fails clearance.

Original reports described missed destinations, spinning, stuck navigation,
unexpected manual E-stops and ineffective calibration. Before correction,
3/50 dashboard tests failed although146 native tests passed. Raw generator
inversion/ratio/resolution mismatch caused false reverse-left odometry.
After correction,50 dashboard tests and18 baseline plant/encoder route runs
pass. No PID, safety limit, GPIO or JSON geometry was changed.

Existing physical route1→2→6→10 /6 m failed moving heading exceeded; positive
commands and inconsistent right feedback are recorded. Earlier right_tracking
latches used old E-stop policy. Current firmware separates automatic FAULT_STOP,
manual timeout and explicit operator E-stop. The physical cause is unresolved;
this audit neither moved motors nor uploaded firmware.

## Acceptance

| Criterion | Status and evidence |
|---|---|
| Dijkstra | PASS:144 all-pairs oracle comparisons;14,400 queries, route fixtures current |
| Product baseline completion | PASS:2 destinations ×3 initial headings ×3 sensor variants=18 runs |
| Encoder baseline arrival≤.05 m | PASS ground truth; odometry agrees within .01 m |
| Disturbed-route completion | FAIL: seed91 static footprint collision; protective command stop PASS |
| Legacy UWB cases | PASS14/14 expectations; mixed quality,08 FAIL and06/07/09/10 WARNING |
| Uncontrolled rotation/deadlock | None in validated baselines; global/physical claim NOT VERIFIED |
| Manual/safety host regressions | PASS with firmware host stubs and dashboard/JavaScript tests |
| Firmware | PASS4 profiles, compile only |
| Physical false-stop-free operation / genuine electrical E-stop | NOT VERIFIED; no new physical test |
| Complete structured stop record | NOT VERIFIED; partial events/telemetry only |
| Physical arrival≤.15 m | BLOCKED on right feedback; existing attempt FAIL |
| Straight error≤5%,90° error≤5° | NOT VERIFIED; independent measurements needed |
| Loaded .5 m/s operation | NOT TESTED; ceiling .5, execution default .1 m/s |
| Real UWB+encoder full route | NOT VERIFIED |
| NVS power-cut persistence | NOT TESTED |

PASS means the specified assertion ran successfully; FAIL means its criterion
was missed; NOT TESTED means no execution; NOT VERIFIED means insufficient
evidence; BLOCKED identifies an external prerequisite. A protective-stop pass
does not turn failed route arrival into success.

## Deliverables and reproduction

See [system audit](SYSTEM_AUDIT.md), [root causes](ROOT_CAUSE_ANALYSIS.md),
[changed files](BUG_FIX_REPORT.md), [architecture](NAVIGATION_ARCHITECTURE.md),
[safety](SAFETY_AND_ESTOP.md), [calibration](HARDWARE_CALIBRATION.md),
[tests](TEST_RESULTS.md) and [limitations](KNOWN_LIMITATIONS.md).
Machine-readable run summaries and relevant file hashes are preserved in
[SYSTEM_AUDIT_EVIDENCE.json](SYSTEM_AUDIT_EVIDENCE.json).
Mathematical change: raw sensor counts now reflect calibrated sign/ratio/count
resolution before shared tracking. Drive/odometry/PID equations remain unchanged.
README defaults and stop contract were corrected. No measured calibration result
was fabricated. Existing dirty work was retained on audit/full-system-2026-12-09.

From repository root with README dependencies:

```powershell
$env:PATH = 'C:\msys64\ucrt64\bin;' + $env:PATH
python scripts/validate_config.py
pio test -e native
python -m unittest discover -s dashboard -p 'test_*.py'
python -m unittest simulator.test_navigation simulator.test_metrics scripts.test_journal_logging
python scripts/test_manual_control.py
python scripts/test_as5600_driver.py
node --test dashboard/test_controls.cjs dashboard/test_route_preview.cjs dashboard/test_websocket.cjs
python scripts/generate_route_fixtures.py --check
python scripts/benchmark_navigation.py --iterations 100
python simulator/main.py --headless --all --no-log
pio run -e esp32-s3-devkitc-1 -e esp32-s3-devkitc-1-mock -e esp32-s3-closed-loop-check -e esp32-s3-commissioning
```

Deployment is a separate authorized/supervised step after GPIO/DIP/power review,
exclusive serial access and configuration/image backup. Use
`pio run -e <profile> --target upload --upload-port <port>` only then.
Compilation is not authorization to flash or move. The next required external
step is the synchronized right-shaft/raw-angle experiment in the calibration guide,
followed by measured clearance and repeated low-speed floor trials.
