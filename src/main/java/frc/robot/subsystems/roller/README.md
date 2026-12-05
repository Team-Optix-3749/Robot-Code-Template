# Roller example

Start here when adding a flywheel, feeder, intake roller or other continuous mechanism.

- `RollerIO`: logged measurements and voltage output; no goals/controller policy.
- `Roller`: `STOPPED`, `VELOCITY`, `VOLTAGE`; validated unit-based requests; PID + velocity feedforward; common output cap/health/disable checks.
- `RollerIOSpark`: one brushless Spark MAX with relative position/velocity conversion and checked configuration/read results.
- `RollerIOSim`: a WPILib FlywheelSim with configured gearing and inertia.
- Replay: `Roller` chooses empty `RollerIO` (no-op); inputs come from the source log.
- Tests: `src/test/java/frc/robot/subsystems/roller/RollerTest.java`.

```java
Robot.roller.requestVelocity(RadiansPerSecond.of(180)); // Direct request.
Robot.roller.atGoal(); // Active nonzero velocity target and measured velocity within tolerance.
Robot.roller.stop();  // Immediate zero, not active zero-speed braking.

// Simple one-subsystem command; owns roller and stops when interrupted.
Robot.roller.velocityCommand(RadiansPerSecond.of(180));
```

`Robot.feeder` is another instance, using a distinct log/tuning name. Both use demonstration flywheel parameters; give different mechanisms their own validated configuration when their motors, gearing, inertia or gains differ. This sample intentionally does not create an averaging/follower abstraction that might hide sign mistakes.

Real hardware is disabled by `RobotHardware.ROLLER_ENABLED` / `FEEDER_ENABLED`. Set the actual ID, gear ratio, inversion/current/voltage/velocity limits and characterize gains before enabling. Requests outside the velocity range or non-finite requests stop; voltage requests use the same guarded cap. Losing valid feedback clears demand, so recovery does not restart an old request.

Roller `atGoal()` is one prerequisite, **not complete shooting readiness**. The example [`Shoot`](../../commands/actions/Shoot.java) combines it with positioned mechanisms and a dwell; B force feed remains a separate operator action.

See [architecture](../../../../../../../docs/ARCHITECTURE.md) and [testing](../../../../../../../docs/TESTING.md).
