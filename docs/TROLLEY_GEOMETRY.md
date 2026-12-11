# Trolley geometry and reference frames

The reference is the midpoint of the rear drive axle, not the body centre.
Body X is forward, body Y left, positive rotation counterclockwise. Global
positions remain in `smart_market_map`, metres, +X right and +Y up.

```text
                  +X / front
             o                 o     passive swivel casters
             |<---- 320 mm ---->|
             |                 |
             |   410 mm base    |     provisional
             |                 |
       [L]--------- O -----------[R]   independent rear drive wheels
        |<-------- 420 mm ------->|
                   rear axle
               +Y points left
```

All four nominal wheel diameters are 127 mm. Overall dimensions are
520 x 490 x 775 mm; width and wheelbase are provisional. Basket dimensions
are 510 x 410 x 330 mm. Target payload is 8–10 kg, not total vehicle mass.
Direct drive uses 200 full steps/revolution, provisional 16 microsteps and
4096 AS5600 counts/revolution. Verify DIP settings physically.

`TrolleyGeometry` in `navigation/calibration.hpp` separates nominal diameter,
physical rear track, effective left/right diameter and effective track. Named
`geometry` JSON values override legacy `robot` geometry through `applyGeometry`.
That function distributes dimensions to drive, odometry and both STEP axes.
The simulator plant uses nominal physical geometry, while the controller uses
effective geometry. Changing effective calibration must not change simulated
ground truth. The Pygame renderer draws the rear axle reference and external
rear wheels with inward front casters.

Zero overhang, caster trail and UWB offset values are accompanied by measurement
flags. A false flag does not establish a verified zero. The footprint display
uses an explicitly provisional symmetric-overhang estimate until measured.
The depicted chassis width is an estimate inside the drive-wheel centres;
actual wheel thickness, basket protrusions and caster envelopes require measurement.

`geometry.replace` applies a complete validated geometry object while stationary;
`geometry.set` applies the three effective dimensions only. The wheel task owns
application and resets control integrators while preserving the current pose.
The navigation task consumes the same effective geometry before subsequent
navigation. Explicit `config.save` persists it in schema 2 NVS. The old schema 1
namespace is preserved but not imported automatically, because its track may
refer to the old 320 mm development model.

`tagToAxle` implements the inverse rigid-body transform. REAL_UWB verification
uses it only when `uwb_offset_measured` is true, using healthy encoder heading.
This does not create an independent absolute heading sensor or an EKF.
