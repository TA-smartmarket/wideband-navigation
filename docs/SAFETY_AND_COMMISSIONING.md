# Safety and commissioning boundaries

No physical validation is claimed. Do not use holding torque (2 Nm) as available
running torque. Verify NEMA23 phase current, driver current selection, actual
TB6600 pulse/DIR requirements, supply headroom, mechanical fixation, encoder
coupling, wiring and a power-removing E-stop before commissioning.

`esp32-s3-commissioning` ignores local bench overrides and enables the existing
watchdog, encoder loop and NVS for USB commissioning. It does not verify GPIO
wiring, driver enable polarity or sensor presence. Missing hardware rejects
calibration. GPIO assignments were not changed by this implementation.

Software arming is per test and expires without heartbeat. The hardware test
speed ceiling is .15 m/s; commissioning begins at .05 m/s. Distances are bounded
at +/-3 m per wheel and elapsed time at 120 s. Encoder/timing/stall/communication
faults cut STEP output and latch FAULT_STOP, independently from the operator's
E-stop. Neutral manual input, STOP or a new ARM acknowledges faults when feedback
is healthy; acknowledging never resumes movement by itself. Only an explicit
operator E-stop command engages E-stop; RESET E-STOP releases that latch. Hardware
watchdog and healthy encoder feedback are required even if commands bypass the UI.

The clear-space checkbox is an operator declaration, not a sensor observation.
Width, wheelbase, caster trail, overhang and UWB offsets need physical evidence.
Static footprint functions exist in the core, but the current hardware calibration
command does not automatically query scene obstacles or establish a certified
swept-volume interlock. Existing Dijkstra scene inflation remains in place;
The distance-navigation executor now checks translating and rotating static
footprints for its routed manoeuvres; calibration moves still require the
separate clear-space procedure. See [the distance guide](DISTANCE_NAVIGATION.md).
There is no dynamic obstacle detection/avoidance claim.

Remaining software scope from the larger master request: live electrical
polarity/microstepping edits, absolute-heading calibration commands, continuous
hold-to-jog wizard, ISR signed commanded-position following-error compensation,
full PID laboratory charts/limits. Existing manual jogging and wheel velocity protection remain
available. These limitations must not be described as completed features.
