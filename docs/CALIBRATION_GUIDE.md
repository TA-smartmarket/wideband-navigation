# Calibration Center operator guide

From the repository root:

```powershell
python -m pip install -r dashboard/requirements.txt
python scripts/build_native_core.py
python dashboard/main.py
```

Open `http://127.0.0.1:8000/calibration` directly. The main website layout and
navigation are preserved; no Calibration Center link is added there. Use simulation first. The page shows SIMULATION or
HARDWARE; calculator output is always theoretical, never sensor data.

## First simulation

1. Leave the navigation dashboard in simulation mode.
2. Keep 127 mm wheels, 420 mm effective track and .05 m/s speed.
3. Select body turn, in-place, 90 degrees. Calculate: expected pulses are
   -2646 left and +2646 right, not evidence of physical execution.
4. Check the test confirmation and execute. The result must say
   **SIMULATION COMPLETE**. Inspect the measured-velocity chart, explicitly
   labelled as an ideal simulated plant.
5. Export JSON and CSV; simulated results remain labelled simulation.

## First physical test

1. Verify wiring/polarity in `pin_config.hpp`, TB6600 current and 1/16 DIP
   settings, supply capability, physical E-stop and encoder magnet alignment.
2. Build `pio run -e esp32-s3-commissioning`. Upload only as a deliberate bench
   operation after verification. This implementation session does not upload.
   The existing local secrets disable encoders/watchdog/NVS in the ordinary
   bench profile; that profile cannot perform calibration.
3. Raise and secure the drive wheels. Connect USB serial at 115200 in the
   navigation dashboard and select hardware mode. Read configuration.
4. Confirm healthy live AS5600 telemetry and watchdog capability. Match the
   working geometry to the device read-back. Select **Left motor shaft**,
   .25 revolutions and .05 m/s. Calculate first.
5. Confirm safe conditions for this test, then **Arm & execute**. The page
   waits for firmware ARMED before sending movement. Verify physical direction,
   approximate 1024 encoder counts and 800 nominal pulses. Stop immediately if
   direction, magnet status, sound or current is abnormal.
6. Repeat on the right, then one revolution each. A missing encoder prevents
   calibration; it is never replaced by invented sensor measurements.
7. Put the trolley on a clear measured floor only after shaft tests pass.
   Start with .25 m straight travel, then 15-degree body turns. Reconfirm clear
   space for every movement. Do not treat a calculated sweep as verified clearance.

## Parameter calibration and persistence

Measure rolling distance externally and obtain actual wheel revolutions. Enter
both in External Measurements to calculate effective diameter. For effective
track, enter signed externally measured body angle and measured left/right wheel
travel. Reject near-zero, implausible or sign-inconsistent values. Encoder heading
is not an independent calibration reference. Inspect microstepping, polarity,
missed steps, tire deformation and slip before attributing errors to geometry.

Recommendations are preview-only. Copy accepted values into Geometry, validate,
apply complete geometry while stationary, read device config, and compare every
value. Test again before **Save active ESP32 configuration to NVS**. Saving is
explicit and uses CRC, backup and byte-for-byte read-back verification. Reboot
and read back again to verify actual persistence. Export working JSON for backup.

Guided batches prepare +/-45, +/-90 and +/-180 degree tests with repetitions.
Loading the next test never moves hardware. Execute, measure and save each run.
The comparison accepts completed hardware runs with independent external angles;
it reports signed mean error, MAE, RMSE, sample standard deviation, maximum error
and success rate. A median effective-track recommendation requires at least
three valid independent travel/angle observations. The one-degree default is a
research target, not a guaranteed physical capability.
