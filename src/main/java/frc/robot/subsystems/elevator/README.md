# Elevator example

Use this example for a limited-travel, gravity-loaded linear position mechanism.

- Goals: `STOW`, `LOW`, `HIGH`, or an explicit WPILib `Distance`.
- Modes: `STOPPED`, `POSITION`, `HOMING`.
- Reference: separate `ReferenceSource`, including verified switch home, reconstructed absolute and explicit manual assumption.
- Control: profiled PID + gravity feedforward in the subsystem; guarded voltage output in all modes.
- Real IO: Spark MAX relative encoder scaled to meters, active-low example DIO home switch.
- Sim IO: WPILib ElevatorSim with gravity and physical travel boundaries.
- Replay: no-op IO, restoring raw relative measurements and switch values from logs.
- Tests: `src/test/java/frc/robot/subsystems/elevator/ElevatorTest.java`.

```java
Robot.elevator.homeCommand(); // Returns a command to bind or schedule; interruptible by stop/reset/disable.
Robot.elevator.requestGoal(Elevator.Goal.HIGH); // False unless healthy and referenced.
Robot.elevator.requestPosition(Meters.of(0.5));
Robot.elevator.hold(); // Explicitly hold current trustworthy height.
Robot.elevator.stop(); // Zero voltage. Does NOT promise to support the load.
```

Requests are direct; there is no `goalCommand` wrapper. A command that owns the elevator issues a request, stays scheduled while it should hold, and stops on end. Coordinated arm + elevator movement is [`../../commands/actions/Stow.java`](../../commands/actions/Stow.java).

Homing uses a bounded low-voltage request. Only a detected home switch with healthy feedback establishes `VERIFIED_HOME`. Timeout, sensor fault, cancellation and disable stop without assuming zero. Verify switch wiring/polarity physically; a DIO bit does not detect every unplugged/shorted failure.

The zero is a **logged subsystem offset** from the raw relative encoder, not an unlogged hardware reset. Replay therefore reconstructs the same coordinate frame through the same homing action. A relative sensor fault invalidates the reference; do not continue position control after a controller reset without deliberate re-reference.

For a known physical reference when homing cannot be completed:

```java
// Disabled-only, stationary, healthy feedback and deliberate operator confirmation required.
boolean accepted = Robot.elevator.assumePosition(Meters.of(0), operatorConfirmed);
```

This records `MANUAL_ASSUMPTION`, never `VERIFIED_HOME`. There is deliberately no easy-to-trigger controller binding for this override. Add a clearly confirmed bring-up interaction if the team needs it. For two-sensor absolute reconstruction, use `seedReconstructedPosition` only after validating a unique healthy/time-aligned resolver result; see [the resolver guide](../../../../../../../docs/ABSOLUTE_POSITION.md).

Directional limits block outward voltage but allow recovery into travel. With no reference, only bounded homing is allowed. A scheduled command holds its requested position while active and stops on end; stopping at a high position can allow sag/backdrive. Validate brakes/restraint and disable behavior before installing a real load.

Real IO is disabled by default. Configure drum radius, gearing, load, travel, current/voltage/homing limits, switch location/polarity and gains before enabling. Example constants are not engineering limits.
