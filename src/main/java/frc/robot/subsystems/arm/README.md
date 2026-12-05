# Arm example

Use this example for an absolute-referenced limited-travel pivot.

- Goals: `STOW`, `LOW`, `HIGH`, or a WPILib `Angle`.
- Modes: `STOPPED`, `POSITION`; no unnecessary homing state for a calibrated absolute mechanism.
- Reference: `ABSOLUTE_SENSOR` only with healthy, configured and calibrated absolute feedback.
- Coordinates: zero radians = horizontal; positive raises the arm. Allowed travel must not cross the signed-angle wrap discontinuity.
- Control: profiled angular PID + `kG * cos(measuredAngle)` gravity compensation.
- Real IO: brushless Spark MAX and direct, one-turn duty-cycle encoder on the arm shaft.
- Sim IO: WPILib SingleJointedArmSim with gravity and travel boundaries.
- Replay: no-op IO and real-robot gains; restore logged absolute measurements before control.
- Tests: `src/test/java/frc/robot/subsystems/arm/ArmTest.java`.

```java
Robot.arm.requestGoal(Arm.Goal.HIGH);
Robot.arm.requestPosition(Radians.of(0.7));
Robot.arm.atGoal(); // Position AND measured velocity tolerance, not profile completion alone.
Robot.arm.hold();   // Explicit active hold of measured position.
Robot.arm.stop();   // Immediate zero voltage, not gravity compensation.
```

The arm has no `goalCommand` wrapper: issue a direct request, then schedule a command that owns the arm and stops it on end. For coordinated arm + elevator movement, bind or schedule [`../../commands/actions/Stow.java`](../../commands/actions/Stow.java).

Real IO stays uncommissioned until both hardware enablement and `ArmConstants.ABSOLUTE_CALIBRATED` are deliberately set after measurement. Check absolute offset/polarity, current limits, gear ratio, physical limits, load/inertia and gains. If the absolute encoder is not directly geared 1:1 to the shaft, adapt IO/reference reconstruction rather than treating its raw angle as the arm's.

Invalid/uncalibrated absolute data immediately stops control and marks the reference untrusted. Healthy absolute data may restore reference availability, but never restores an old motion request. Reissuing a goal is deliberate. Impossible angles are rejected; finite checks occur before range tests. The same voltage cap and directional guards apply to control and gravity compensation.

An active goal is not the same as being stopped. Canceling a goal command removes power; brakes and safe sag/backdrive behavior must be verified physically. Do not introduce a silent default hold or a raw dashboard voltage bypass.
