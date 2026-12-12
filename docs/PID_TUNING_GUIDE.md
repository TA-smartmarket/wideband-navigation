# PID tuning

The center applies temporary left wheel, right wheel or navigation heading
Kp/Ki/Kd through the existing bounded `pid.set` protocol (finite values in 0–10).
Each wheel uses the existing feedforward plus bounded velocity PID, anti-windup,
integral limits, derivative filtering and persistent velocity-error protection.
Geometry changes reset wheel integrators. Explicit NVS save retains accepted gains.

Begin with raised wheels and .05 m/s bounded shaft movements. Change one gain
at a time. Compare target/actual RPM, error, P/I/D, saturation and tracking-fault
fields in recorded hardware telemetry. Do not increase gains to hide wrong
microstepping, polarity, magnet problems or insufficient running torque.

Heading PID tuning applies to navigation. Commissioning wheel-position tests
do not use the navigation heading PID. Their body-angle estimate comes from
encoder odometry, with no fabricated IMU or independent heading confidence.
The initial heading example Kp=2, Ki=0, Kd=.1 is an engineering starting point,
not a measured tuning result; existing navigation tuning is preserved.

The current chart shows measured left/right wheel speed; the JSON report retains
the complete available hardware telemetry. Separate nine-channel oscilloscope
views, runtime editing of all PID filter/output limits and full dynamic response
metrics are not implemented by this change. Final external angles alone cannot
measure overshoot or settling time; report fields for those remain null rather
than fabricated. No automatic hardware PID tuning was added.
