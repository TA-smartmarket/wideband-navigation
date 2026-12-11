# Authorized upload follow-up — 9 December 2026

The operator authorized upload, motor tests and new physical calibration after
the system audit. Confirmation that the operator is present, drive wheels are
secured off the floor and an immediate stop is available was requested before
motor movement. That physical-condition confirmation is still pending.

## Executed evidence

Session: `hardware_logs/bench_followup_20261209_144820/`.

- The existing dashboard serial connection on COM9 supplied fresh device config.
  E-stop was commanded; stopped wheel telemetry was verified and archived before
  disconnecting the dashboard for exclusive upload access.
- `pio run -e esp32-s3-devkitc-1 --target upload --upload-port COM9` succeeded
  at 115200 baud, with esptool flash hash verification and reboot.
- The active bench profile retains encoder feedback and watchdog enabled, NVS
  disabled and the existing USB mock-position transport selection. No fake
  position samples were sent. The commissioning profile was not substituted:
  ignoring local overrides would also select the real UART path on console pins.
- Image SHA256:
  `611c30d214b870b9c3fdc4eb59edf0847d610bb23af0433ceb29febc031bac0b`.
  This matches the earlier physical milk-route image: reinstalling it does not
  constitute a firmware fix for the unresolved right feedback. The audit fix
  changed simulator sample generation.
- Direct serial diagnostics after upload recorded 18 wheel packets and 18
  navigation packets over nine seconds. Boot ID was 513327023. All observed
  wheel outputs were zero, STEP deltas were zero, final state EMERGENCY_STOP,
  encoder acquisition healthy, and deadline misses zero. Raw readings in that
  window remained left1261/right1194. This establishes stationary acquisition,
  not physical shaft-angle correctness.

Raw serial, configuration, before/after snapshots, upload output and image hash
are saved in the session directory. The dashboard connection was restored and
E-stop/zero outputs checked again; reconnect can reset the ESP via USB-UART.

## Outstanding physical work

No motor movement command, E-stop reset for motion, geometry/PID change, NVS
write or new physical calibration was performed in this follow-up. The next
test requires the pending operator-condition confirmation. Begin with a
synchronized right-shaft/raw-angle check under disabled drive; then use bounded
individual-wheel motion only if the feedback evidence supports proceeding.
Do not infer floor navigation readiness or calibrated accuracy from this upload.

## Subsequent encoder channel correction

The operator supplied a working standalone AS5600 sketch and confirmed that
turning only the physical right wheel changes its RIGHT reading. That sketch
uses left SDA/SCL17/18 and right8/9. The project had those feedback channels
swapped. pin_config.hpp and the current README/wiring tables were corrected to
match the operator's verified channel identity. Direction signs and motor pins
were left unchanged pending their separate physical checks.

Both host driver/control harnesses passed; a regression checks independent
right-channel accumulation. The ESP32-S3 normal build and upload succeeded,
including esptool hash verification. New image SHA256 is
`610b5df82e19340e5901ceb7fdbdc7f44e7449bcdc72a69c4c6d976ea9caee09`.
The session directory prefixed `hardware_logs/encoder_mapping_` preserves the
operator's reference sketch, build/upload logs, image hash and serial evidence.

Post-upload direct serial captured 12 wheel packets over six seconds, all
outputs zero, no STEP growth, E-stop active and final encoder health true.
That boot reported 14 rejected left samples; final acquisition recovered, but
this is not evidence of an entirely rejection-free startup. A manual right-wheel
recording window was then opened under E-stop, with no motor movement commands.
Its result requires operator completion and analysis before claiming project
channel tracking physically verified. Full autonomous-loop success is not implied.

The attempted manual window ended early with a Windows serial access error
(`GetOverlappedResult`, access denied). Its partial 92 wheel packets cover
45.5 seconds: left count range0..7, right-1..0, zero STEP growth and zero outputs.
No completed manual turn was confirmed during that window. The partial summary
is marked INTERRUPTED, not a failed physical encoder or successful channel test.
The next check still needs a synchronized operator turn with fresh project
telemetry; stationary samples alone cannot verify the mapping dynamically.

## Sequential hand-turn verification after dashboard restart

The operator then reported turning the right physical wheel first, followed by
the left. Fresh `logs/hardware_20261209_163707.jsonl` confirms separate channels:
at uptime919021–921521ms, right counts change +1846 and left changes0;
at922021–924521ms, left counts change -572 and right changes0. Thus physical
left/right feedback identity is now verified for this hand-turn sequence on
the corrected project firmware. Both channels respond independently.

Across the 302 wheel packets analyzed, encoder health remained true, motor
outputs were zero and STEP counters did not increase. The derived window
summary is `logs/encoder_channel_check_latest.json`. Neither physical angle nor
floor distance was independently measured. The left turn's physical direction
still needs confirmation: a negative left count should not be changed to positive
until the operator confirms that this particular turn was forward. No PID,
direction setting or commanded motor movement was changed for this check.
