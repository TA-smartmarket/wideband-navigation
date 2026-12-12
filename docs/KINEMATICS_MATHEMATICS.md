# Kinematics and calibration mathematics

Implementation: `calibration.cpp`, `differential_drive.cpp`, `stepper.cpp`,
`odometry.cpp`. Dashboard calculations call `nav_calibration_calculate` through
the existing ctypes loader. Python does not implement a second motion controller.

| Quantity | Equation and units | Nominal substitution / result |
|---|---|---|
| Radius | r = D/2, m | 0.127/2 = 0.0635 m |
| Circumference | C = pi D, m/rev | pi x 0.127 = 0.398982267 m/rev |
| Pulses/rev | (360/step angle) x microsteps | (360/1.8) x 16 = 3200 |
| Distance/pulse | C / pulses per rev | 0.124681959 mm |
| Encoder angle | 360/4096, degrees/count | 0.087890625 degrees |
| Encoder travel | C/4096, m/count | about 0.097408 mm |
| Motor speed | 60 v / C, RPM | 0.5 m/s gives about 75.19 RPM |
| STEP frequency | abs(v) x 3200 / C, Hz | 0.5 m/s gives about 4010 Hz |
| Inverse drive | vL = v-B omega/2; vR = v+B omega/2 | v=.2, R=.5: omega=.4; vL=.116, vR=.284 m/s |
| Forward drive | v=(vR+vL)/2; omega=(vR-vL)/B | B=.420 m initially |
| In-place displacement | sL=-B theta/2; sR=+B theta/2 | 90 degrees gives -/+0.329867229 m |
| Motor displacement | round(s x pulsesPerRev / (pi D)) | 90: 2646; 180: 5291; 360: 10583 pulses per wheel |
| Encoder displacement | s x 4096 / (pi D) | 90 degrees gives about 3386 counts per wheel |
| Arc displacement | sL=(R-B/2)theta; sR=(R+B/2)theta | R=0 in-place; R=+/-B/2 pivot |
| Diameter calibration | D = externally measured travel / (pi x measured revolutions) | 0.98 m at 1/(pi x .127) rev gives .12446 m |
| Track calibration | B=(measured right travel - measured left travel)/external angle | nominal 90-degree wheel travel, actual 87 degrees: .434482759 m |

Use each wheel's effective diameter independently. Positive body rotation means
left wheel reverse, right wheel forward for an in-place turn. A negative angle
reverses both signs. Signed radii distinguish left/right pivots; changing radius
sign and angle sign can be necessary to keep the moving outer wheel forward.

Wheel-speed saturation divides both commands by the same maximum magnitude
before deliberate per-wheel gain trim. This preserves requested curvature at
the speed limit. The nominal nonlinear model is dx/dt=v cos(theta),
dy/dt=v sin(theta), dtheta/dt=omega. Independent radii first convert measured
wheel revolutions to dsL and dsR; ds=(dsL+dsR)/2 and dtheta=(dsR-dsL)/B.
Odometry uses an exact constant-twist chord factor sin(dtheta/2)/(dtheta/2),
with a series approximation near zero. It retains normalized and continuous
heading; 360-degree calibration never becomes zero motion.

For a trapezoid, acceleration time is vmax/a, ramp distance vmax²/(2a), braking
distance v²/(2d). If the segment is too short, peak speed is
sqrt(2 distance a d/(a+d)); for equal ramps this is sqrt(distance a).
A .329867229 m wheel move at .15 m/s and .30 m/s² ramps has .5 s acceleration,
about 1.699115 s cruise and 2.699115 s ideal total duration. The feedback test
adds settling and can differ from this ideal prediction.

Caster mounting radius sqrt(.410²+.160²) is about .440114 m; its nominal
90-degree path is about .691329 m. Caster tire contact is not the mounting
centre, especially during swivel transients. The body corner sweep estimate
is about .5256 m before margin; the calculator adds a .05 m engineering margin.
`footprintCollides` uses oriented bounding rectangles including caster and wheel
extents. `turningSweepCollides` samples angular motion with conservative extra
inflation for between-sample corner travel. These are static geometry utilities,
not dynamic obstacle avoidance or a hardware-certified clearance system.
