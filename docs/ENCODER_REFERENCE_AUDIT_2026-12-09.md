# Encoder audit against the operator's working sketch

Reference: the dual-AS5600 sketch attached by the operator again on9 December
2026. The operator reports that both encoders respond correctly with that sketch.
That report is evidence; sensor damage has not been established. This audit
compares implementation behavior before assigning a physical cause.

## Confirmed software defects and changes

| Defect | Source / correction | Verification |
|---|---|---|
| A stale accepted angle looked like the latest sensor read | as5600_encoder.cpp only supplied tracker.sample(); telemetry.cpp serialized its last accepted raw_count. New separate EncoderAcquisition records the latest complete read and whether tracking accepted it. WheelControlSnapshot and encoder_diagnostics transmit both stages. | Host driver test rejects an implausible read, then simulates bus loss and an ambiguous gap. Fresh acquisition continues to update; accepted counts remain unchanged and unhealthy until appropriate recovery. |
| Magnet validity rejection counted as I2C failure | DualAs5600::sample treated every false As5600Device::read return as communication failure, including completed I2C reads with invalid magnet status. Successful transactions with rejected magnet status now mark an invalid sample instead. | Host test verifies unchanged communication-failure count, incremented rejection count and unhealthy tracking for status0x30. |
| Invalid raw/timestamp guard could leave previous sample healthy | WheelEncoderTracker::update incremented rejection count for raw>=resolution or timestamp0 but did not invalidate sample.valid. All rejected branches now use markInvalidSample. | Native regression verifies invalid raw4096 cannot retain healthy status or change position; subsequent valid recovery respects the existing gap checks. |

These changes preserve protection: no rejected raw value is integrated into
control position, and a completed I2C transaction alone does not grant motion.
The additions are diagnostic firmware fields and a portable invalid-sample
operation; no C ABI struct/schema replacement, pin change, gain change, tolerance
increase or automatic restart was introduced in this audit.

## Direct comparison

| Item | Operator sketch | Project |
|---|---|---|
| Left SDA/SCL |17/18|17/18|
| Right SDA/SCL |8/9|8/9|
| I2C controllers |left0/right1|left0/right1|
| Bus speed/address |100kHz /0x36|100kHz /0x36|
| Registers |STATUS0x0B, RAW_ANGLE0x0C|same|
| Transaction |repeated-start then two-byte angle read|same|
| Angle mask |combined word &0x0FFF|high byte &0x0F then combine; equivalent|
| Wrap |delta>2048 subtract4096; delta<-2048 add4096|same for4096-count sensor|
| Direction |+1 for both|left inverted, right normal, from configuration|
| Wheel diameter |.100m|.127m nominal; separate effective diameters|
| Sample timing |20ms; micros after each read|nominal10ms wheel task; common supplied sample timestamp|
| RPM |instantaneous delta/time|raw RPM plus alpha.25 filtered RPM used by control|
| Magnet warning |MD required; weak/strong flags printed but accepted|weak/strong flags rejected for control; latest acquisition remains visible|
| Read failure |reinitializes previous angle on next successful read|marks unhealthy; ambiguous sampling gaps require explicit stopped reset|
| Output |text every200ms|NDJSON every500ms with navigation, wheel and verification packets|
| Execution environment |sensor-only loop|FreeRTOS, STEP ISR, PID, navigation, serial/MQTT|

Full forward/reverse revolutions at10ms and20ms, with both direction settings,
are now tested against known4096-count outcomes and expected RPM. Normal
conversion matches the reference's units. The reference's .100m distance values
must not be compared directly to .127m values: for equal revolutions the latter
are1.27 times larger. A negative left count can also be explained by configured
inversion; it does not alone identify physical wheel direction.

The reference's automatic read reinitialization avoids a permanently stale
counter but discards unobserved motion. Copying that behavior into autonomous
odometry without invalidating pose would hide a localization gap. The project
therefore retains the explicit recovery requirement and exposes fresh acquisition
independently. This is an intentional control-safety difference, not proof of
a defective sensor.

## Reading the corrected diagnostics

Each wheel has two stages:

```json
{
  "encoder_diagnostics": {
    "left_read": {"raw_angle": 2100, "timestamp_us": 2010000, "ok": true, "accepted": false}
  },
  "left": {"raw_angle": 100, "encoder_counts": 0},
  "encoder_healthy": false
}
```

This is a synthetic test example, not physical telemetry. It shows a complete
new read rejected by tracking; left.raw_angle remains the accepted control
sample. If ok=false, the acquisition angle/time are historical and must not
be described as a fresh read. If ok=true and accepted=true, acquisition and
accepted raw angles must agree for that cycle. The sample timestamp still uses
the wheel task's supplied clock; this does not add per-transaction timing capture.

## Limits of the diagnosis

The previous .05m/s physical run showed left raw498→505→681→806 under positive
recorded target/output, while the earlier jog showed703→646→549→498. Those
particular samples were healthy with no rejection. The stale-angle diagnostic
bug cannot explain that particular healthy raw reversal. Its actual cause is
still unverified; this audit does not relabel it as fixed hardware or successful
manual .5m/s operation. A global sign change also cannot resolve a locally
non-monotonic raw sequence by itself.

Earlier manual full-turn records also had uncertain motion/recording alignment
and wheel naming. A later continuous trace captured RIGHT movement during a
reported left-wheel turn. That mismatch is recorded without asserting which
physical component is wrong. No additional motor movement was performed in
this reference audit.

The navigation task can still block on SerialOutputGuard/TelemetryPublisher
mutexes and synchronous serial writes. Existing overrun/heartbeat events remain
a separate scheduling risk, not solved by acquisition diagnostics. Browser
background throttling is also separate. No timeout was relaxed.

The corrected code must be distinguished from the currently flashed image:
compile/host evidence does not establish on-device behavior.

## Final validation for this change

| Check | Result |
|---|---|
| Native PlatformIO |148/148 cases passed|
| Firmware AS5600 host harness |PASS: independent acquisition, invalid magnet, bus/short reads, gap and reset|
| Firmware manual host harness |PASS, including10s at.5m/s with synthetic feedback|
| Dashboard unittest discovery |50/50 passed after native library rebuild|
| Simulator unittest methods |5/5 passed, including18 baseline route subcases and a protective-stop test|
| Native library provenance |PASS|
| Configuration validation |PASS|
| Normal and mock ESP32-S3 builds |2/2 successful; RAM138944bytes, flash988853bytes|
| New firmware upload / physical test |NOT PERFORMED in this reference audit|

The dashboard was disconnected from COM9 at inspection time. This change was
left compile-tested without taking over the operator's serial session or
overwriting a potentially active standalone reference sketch. Existing upload
and bench evidence belongs to earlier firmware images. The new acquisition
fields become available on the device only after this image is uploaded.

Subsequent operator-authorized upload and powered tests are recorded in
[the diagnostic bench report](ENCODER_DIAGNOSTIC_BENCH_2026-12-09.md). That later
session confirmed the new fields on-device and captured a left ML weak-field
indication triggering rejection at .10m/s. The NOT PERFORMED entry above records
the preceding code-audit phase; it is not the latest deployment status.
