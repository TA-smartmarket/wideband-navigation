# AS5600 calibration

Both sensors have address 0x36 and use independent I2C controllers. Pin selection
remains in `pin_config.hpp`. `As5600Device` requires magnet detected and rejects
weak/strong magnet indications. The tracker rejects invalid counts, nonmonotonic
timestamps, implausible speed and gaps that could hide half a sensor revolution.
Cumulative counts use the existing wide integer counter; angle wrap in either
direction is handled by the shared `WheelEncoderTracker`.

Raise both drive wheels. At rest, compare raw angles over several seconds and
verify magnet stability. Run a .25 revolution shaft test at .05 m/s. Its nominal
targets are 800 STEP pulses and 1024 encoder counts. One revolution is 3200 pulses
and 4096 counts. Check forward and reverse separately; encoder polarity must
match body-forward wheel travel, independently from electrical DIR polarity.

An unhealthy encoder prevents arming and faults an active test. After an ambiguous
sampling gap, stop, explicitly zero encoders through the existing control API,
and re-establish physical pose. Never compensate wrong polarity with a negative
diameter. Encoder motion cannot establish tire slip, global position or true
chassis heading. STEP counters are issued commands, not measured wheel travel.

Direction/microstep electrical settings still require checking against real
hardware. The current Calibration Center does not expose a live polarity or
microstep editor; those settings remain in the existing configuration/firmware
workflow. Do not change DIP switches while energized.
