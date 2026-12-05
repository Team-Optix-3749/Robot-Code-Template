# Optix FRC Template

A Java 25 / WPILib 2027.0.0-alpha-8 starting point for Systemcore, extracted from Team 3749's 2026 robot code. The Gradle project is **at the repository root**—open this folder in WPILib VS Code, not the former `Template/` subfolder.

**This is a preview template, not a kickoff or competition release, and not commissioned robot software.** All example motor/device groups are disabled on real hardware, the arm and swerve calibrations are unset, and no camera is enabled. The examples work in desktop simulation without changing those safeguards. No real mechanism, autonomous routine, or calibration is competition-approved by this repository. See the [WPILib 2027 alpha 8 release notes](https://github.com/wpilibsuite/allwpilib/releases/tag/v2027.0.0-alpha-8), [commissioning](docs/BRINGUP.md) and [desktop examples](docs/TESTING.md).

## Start here

1. Install WPILib 2027.0.0-alpha-8 with Java 25 and a Systemcore image 14+.
2. Open this repository and run:
   ```sh
   ./gradlew build                # Compile/package, formatting check and both test suites
   ./gradlew run                  # Desktop simulation; replay flags are documented in testing
   ```
   On Windows, use `gradlew.bat` instead of `./gradlew`.
3. Read [the architecture](docs/ARCHITECTURE.md) and the relevant [example subsystem](#example-subsystems).
4. Before enabling hardware, complete [bring-up and qualification](docs/BRINGUP.md).

Useful commands:

```sh
./gradlew test --tests 'frc.robot.subsystems.roller.RollerTest'
./gradlew spotlessApply           # Explicitly format Java; inspect the resulting diff
./gradlew spotlessCheck
./gradlew run                     # Desktop simulation or replay, not driver practice
./gradlew deploy                  # Only after hardware review and configuration
```

Reports: `build/reports/tests/test/index.html` and `build/reports/tests/robotSmokeTest/index.html`. See [testing](docs/TESTING.md) for writing a first test, fixtures, troubleshooting and CI expectations.

## What is standardized

- Commands keep using **`Robot.drive`, `Robot.roller`, `Robot.elevator`, `Robot.arm`, ...**. No subsystem-injected command style is required.
- Subsystems receive **IO in their constructors**, and each production constructor selects real, simulated or no-op replay IO.
- Every actuator follows **acquire inputs → `Logger.processInputs` → derive/control → guard outputs → log outputs**.
- Goals, control modes and reference provenance are distinct. `stop()` means **zero voltage**, not active hold.
- Public mechanism requests use WPILib units; IO and internal math use explicitly named SI-unit primitives.
- Commands own every actuator they write and stop them on interruption. Constructors do not start hardware motion or schedule child commands.
- Ordinary shooting continuously gates feeding on measured readiness plus a dwell. **B is force feed**, bypassing readiness but not hardware/output guards.
- Real startup, simulation and replay are different execution modes. Replay never constructs simulated motors or real devices and uses real-robot gains.

## Example subsystems

| Example | Teaches | Reference |
| --- | --- | --- |
| [Roller](src/main/java/frc/robot/subsystems/roller/README.md) | Velocity/voltage modes, motor health, software PID/feedforward | No positional reference needed |
| [Elevator](src/main/java/frc/robot/subsystems/elevator/README.md) | Profiled positions, homing, interruption/timeout, directional limits, explicit assumed zero | Home switch, reconstructed absolute or manual assumption |
| [Arm](src/main/java/frc/robot/subsystems/arm/README.md) | Profiled angular goals, absolute feedback, gravity compensation | Calibrated absolute encoder |

Each includes an IO interface, Spark real IO, WPILib physics simulation, no-op replay selection, and fake-IO/scheduler/simulation tests. `Robot.feeder` is a second Roller instance to demonstrate coordinated command ownership—not a special subsystem framework.

**Example bindings:** sticks = field-relative drive; right trigger = readiness-gated example shot; B = force feed; left bumper = home elevator; hold A = stow arm/elevator; X or Start = cancel the current actions and stop. These are examples, not retained 2026 game bindings. Software stop is not a latched emergency stop; use the DS disable/e-stop for safety. `whileTrue` actions interrupted by B require a release/repress to restart.

## Autonomous and logging

Autonomous uses native Choreo factories, routines, splits and timed/spatial events, with automatic bounded arrival recovery before advancing or branching. PathPlanner is used only for drivetrain-only navigate → align → stop commands. Per-run results, owned action cleanup, measured settling, AdvantageKit/replay, REV status logging and build/Git metadata remain. The template does not add another planner, marker dispatcher, navgrid parser or trajectory-validation layer.

- [Choreo routines, arrival/branching and drive-to-pose](docs/AUTONOMOUS.md)
- [Replay and log verification](docs/TESTING.md#record-and-replay)
- [Two-absolute-encoder reconstruction / generalized CRT](docs/ABSOLUTE_POSITION.md)
- [Review and hardware bring-up](docs/BRINGUP.md)
- [Source provenance and extraction boundaries](docs/PROVENANCE.md)

`ExampleStraight` is an analytic desktop demonstration, offered only in simulation/replay. `SweepNFill.traj` from the known-good 2026 **`sweep n fill`** is pinned in test resources; both-alliance drive/marker regression tests do **not** qualify its old game-specific intake/shooter behavior on new hardware.

## Configuration and safety

`config/RobotHardware.java` contains group enable flags and example IDs. Set dimensions/gearing/offsets/current limits in each mechanism's constants and `DriveConstants`. Confirm the field and camera transforms in `VisionConfig`. PathPlanner's example physical model is in `NavigationConfig`; real navigation remains inhibited until deliberately qualified. **Do not merely flip the enable flags.** REV read status and CAN signal latency are useful diagnostics, not a replacement for disconnect/reset testing or physical safety devices.

Live tuning is off (`RuntimeConfig.TUNING_ENABLED = false`). Enabled tunables are logged, bounded gains—not dashboard motor-voltage overrides. Any added manual/tuning output must pass the same reference, mode, voltage and directional checks as normal control.

### Event-deploy snapshots

On branches starting with `event`, a deploy invocation automatically stages and commits all nonignored changes **before** generating build metadata. This preserves the team's event workflow. Normal builds/tests do not commit or modify tracked files. Review untracked files before event deployment; the snapshot includes them. A snapshot records a **deploy attempt**, not proof of successful installation. Record the resulting SHA and successful deploy in the bring-up log.

This repository does not modify or depend on a sibling checkout of the 2026 robot repository.
