# Navigation execution

Portable C++17 remains the navigation source of truth. Python/browser code
selects missions, models measurements, renders and transports data.

```mermaid
flowchart TD
  Product[Product selection / shared C++ preview] --> Init[Known physical START and yaw]
  Init --> Arm[Destination then explicit ARM / START]
  Arm --> Plan[C++ Dijkstra and checked entry leg]
  Plan --> Execute[MotionExecutor align / rotate / move / settle]
  Execute --> IK[Differential drive wheel commands]
  IK --> Wheel[Wheel task reference ramp and RPM PID]
  Wheel --> STEP[Hardware timer STEP/DIR]
  STEP --> Physical[Physical wheels]
  Physical --> Enc[AS5600 raw angle / two I2C buses]
  Enc --> Track[Shared wrap / validity / sign / ratio]
  Track --> Odom[Differential odometry]
  Odom --> Verify[Position verification]
  UWB[External processed UWB] --> Verify
  Verify --> Correct[Bounded x/y correction / preserve heading]
  Correct --> Execute
  Execute --> Arrival[ARRIVED / zero command]
  Safety[E-stop and protective faults] --> Wheel
```

Entry node1=(.9,1.2), milk node10=(3.3,4.8); recorded route1→2→6→10
totals 2.4+1.8+1.8=6 m. Product node11 is also configured. Resolve nodes
from graph data. Footprint filtering can reject routes that a point graph accepts.

Distance execution uses signed encoder motion, bounded rotation/translation,
settled arrival, instruction deadlines, corridor/heading and footprint checks.
Status includes route, current/next node, segment progress, remaining distance,
pose, execution errors and elapsed time. Wheel telemetry supplies actual RPM/
encoder/controller data. STEP counts are commands, not measured wheel travel.

Legacy UWB scenarios disable execution.enabled and use the shared path follower;
dashboard simulation uses the encoder distance executor. Passing the legacy
14-scenario suite alone cannot validate hardware execution.

The plant generates quantized raw sensor data; shared C++ computes the estimated
pose. Ground truth generates synthetic sensors and scores error, without being
submitted directly as encoder-mode measured pose. The model lacks validated
torque, slip, caster, battery and sensor-field physics.

See [architecture](architecture.md), [contracts](data_contract.md) and
[system audit](SYSTEM_AUDIT.md) for task/concurrency/configuration limits.
