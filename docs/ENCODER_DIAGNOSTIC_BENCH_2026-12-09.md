# Uploaded diagnostic firmware and powered encoder bench

The operator explicitly authorized upload and agent-controlled motor movement,
and confirmed both drive wheels raised with supervision and accessible power
stop. These are raised-wheel tests, not independent floor navigation or distance
calibration. Evidence is stored in
`hardware_logs/encoder_diagnostic_bench_20261209_180235/`.

## Deployment and acquisition

The normal ESP32-S3 profile uploaded successfully toCOM9 at115200baud; esptool
verified flash hash. The session manifest records the image SHA256 and working
configuration. New telemetry was confirmed on boot2115185395, including latest
left_read/right_read and accepted control samples. Encoder acquisition and
watchdog were enabled; NVS remained disabled. No gain, polarity, geometry,
tracking limit or timeout was changed during these bench runs.

## Executed movement

| Test | Result |
|---|---|
| Left-only .02m/s,2s bound | Left+130counts /340STEP; right0. Completed with fresh accepted I2C readings. |
| Right-only .02m/s,2s bound | Right+387counts /320STEP; left-3counts noise. Completed. |
| Left-only .02m/s,6s bound | Left+1370counts /949STEP. Operator observed smooth one-direction rotation. Feedback RPM varied about.7–6.7 around3.008 target. |
| Both .05m/s,4s bound | Completed without fault: left+1820/right+2064counts; left1604/right1587STEP. |
| Both .10m/s,4s requested | Aborted after approximately2.9s heartbeat span: encoder health became false. Left+873/right+2211counts. |
| .25 and .50m/s stages | Not executed because the .10 stage failed. |

All runs ended with zero output and commanded E-stop. STEP values are emitted
commands, not an independent wheel displacement reference. Differences between
counts and pulses must not be converted into a calibration multiplier without
physical measurement and valid sensor transfer.

## Confirmed trigger of the .10m/s stop

At wheel telemetry uptime319521ms:

```text
left STATUS =119 (0x77), previously103 (0x67)
left latest read =2526, ok=true, accepted=false
left last accepted raw =2507, timestamp319065481us
left communication failures =0
left rejected samples =45
fault_reason =encoder_feedback
right STATUS =103, latest read ok=true, accepted=true
```

The changed status bit is0x10/ML. The manufacturer datasheet defines ML as
maximum AGC gain overflow / magnet too weak. This establishes that the project
rejected a left weak-field indication while I2C reads continued; it does not
establish a broken sensor, the exact mounting defect, or the cause of every
earlier stop. Source: [ams AS5600 datasheet, register map and STATUS description,
pages18/20](https://www.mouser.com/pdfdocs/AMS_AS5600_Datasheet_EN.PDF).

The operator's standalone sketch checks MD for acceptance and prints
CHECK MAGNET when status&0x18 is nonzero. Consequently it can keep printing
angles in precisely the warning condition that the control firmware rejects.
The two observations are compatible; visible angle output alone does not
establish a valid feedback signal throughout a powered wheel revolution.

After the warning clears, the accepted timestamp can still remain held because
the missed-angle interval is ambiguous. The latest-read timestamp continues to
advance. That is now visible separately and requires explicit stopped tracking
reinitialization after the cause is addressed; no automatic restart was used.

## Next physical prerequisite

With motor-driver power off, inspect left magnet centering, retention and airgap
through a complete shaft revolution. The datasheet recommends an AGC value near
the middle of its range and adjusting airgap accordingly; no AGC or magnitude
reading was acquired in this session, so no numerical gap or calibration value
is prescribed. Repeat a bounded powered test only after the field indication is
reliable. Keep genuine fault and E-stop protection active.

The .5m/s operating condition, independent travelled-distance accuracy and a
complete autonomous floor route remain NOT VERIFIED/NOT TESTED. The precise
external magnetic/mechanical cause is still unverified. The current device
was left at E-stop with both motor outputs zero.


## Retest after operator-reported magnet repair

The operator reported that the left magnet mounting had been checked/repaired
with driver power off, and confirmed raised wheels and supervision. Before
recovery, 20 stationary snapshots over approximately 10 seconds had both STATUS
values 103 and successful reads, with the left tracker still latched invalid.
An explicit stopped encoder zero restored healthy samples on both buses.
The separate wheel fault latch was acknowledged with navigation.stop; no motion
occurred during that recovery. The initial helper preflight aborted because
estop.reset alone did not clear that wheel fault latch.

A subsequent both-wheel 0.05 m/s test, requested for 6 seconds, aborted after
approximately 0.516 seconds between first and last heartbeat. At wheel uptime
957021 ms, left STATUS was again 119 (0x77), with 16 rejected samples and zero
communication failures; latest read succeeded but was not accepted. Right
STATUS was 103, read succeeded and was accepted, with no rejected samples or
communication failures. Both axes emitted only 22 additional STEP pulses.
The brief left count reversal is recorded but is insufficient evidence to change
encoder polarity. No higher-speed stage was attempted.

Evidence: stationary_followup.json, repaired_both_005_run.jsonl,
repaired_both_005_run_result.json, and repaired_final_stopped.json in the same
bench folder. Final E-stop and both output RPM values of zero were verified.
The left weak-field indication remains unresolved; independent hand rotation
with motor-driver power off is the next diagnostic to distinguish powered-only
behavior from a warning that also occurs without powered motor movement.
