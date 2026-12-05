# Architecture and working conventions


```text
build.gradle, gradlew, vendordeps/    Java 25 / WPILib 2027 alpha project and pinned vendors
.github/                            CI and practical PR review checklist
src/main/java/frc/robot/
  Main.java, Robot.java              entry point, startup and mode transitions
  config/                           hardware, runtime policy, constants and bindings
  telemetry/                        process-wide AdvantageKit startup
  subsystems/
    roller/, elevator/, arm/        canonical mechanism examples
    drive/                          REV/CANcoder modules, gyro, pose estimation, output guards
    vision/                         observations, rejection, uncertainty and camera health
  commands/                         operator commands
  commands/actions/                 coordinated multi-subsystem movements (Shoot, Stow)
  commands/drive/                   bounded pose alignment and native PathPlanner drive-to-pose
  auto/                             native Choreo routine lifetime, results, chooser, navigation setup
  utils/                            focused shared helpers, reference enum and position resolver
src/main/deploy/choreo/              deployed trajectories, not seasonal copies by default
src/test/java/frc/robot/             pure, fake IO, scheduler, sim and process tests
src/test/resources/choreo/           pinned 2026 sweep n fill regression fixture
```

Use lowercase Java packages with matching directory names. Do not reintroduce `Swerve`/`swerve` or `Roller`/`roller` case mismatches that only fail on Linux.

## Startup ownership

`Robot` starts logging in its constructor, then constructs every subsystem in a fixed order and finally the command objects:

```text
Telemetry.start
  -> subsystem-owned IO: new Drive(mode), rollers, Elevator, Arm, Vision
  -> Navigation, ButtonBindings, AutoChooser (disabled-time preparation)
```

Each subsystem selects its own IO from `RuntimeConfig.Mode`: real Spark/PhotonVision IO for enabled `REAL` devices, `ModuleIOSim`/`RollerIOSim`/`...` for `SIM`, and empty IO for disabled `REAL` and `REPLAY`. Replay still uses real-robot gains. Direct assignments replace any factory or container.

A command constructor can read `Robot.*` to declare requirements because it runs after subsystem construction. **No static command instances** or subsystem constructors that create cross-subsystem commands. Global subsystem access is the team convention; IO injection is the testing seam, not an attempt to change command access. No general `RobotContainer`, dependency-injection library, universal mechanism superclass or multi-robot profile framework is needed.

## Subsystem contract

For each subsystem, make these sections recognizable:

1. Enums/goals and dependencies.
2. Cached logged inputs and controller state.
3. Constructor accepting IO and, when needed, execution mode for gains; a production overload selects IO.
4. Validated request methods (`requestVelocity`, `requestPosition`, `requestGoal`, `requestHome`).
5. `stop`, measured getters, health/reference/readiness predicates.
6. Simple one-mechanism command factories (`homeCommand`, `velocityCommand`).
7. `periodic`: input acquisition, logging, estimation/control, guarded write and telemetry.
8. Resource cleanup (`AutoCloseable` for hardware/sim fixtures).

Use enums for actual, useful states—not to force every mechanism into the same enum. The Roller needs no homing enum; the Elevator does. Scalar setpoints are allowed when enum goals are not sufficient.

### Goals, modes and references

- **Goal:** destination or requested measured quantity (`LOW`, `HIGH`, 180 rad/s).
- **Control mode:** how to act (`STOPPED`, `POSITION`, `VELOCITY`, `VOLTAGE`, `HOMING` as applicable).
- **Reference source:** why a position is trustworthy (`ABSOLUTE_SENSOR`, `VERIFIED_HOME`, `RECONSTRUCTED_ABSOLUTE`, `MANUAL_ASSUMPTION`, or `UNREFERENCED`).

`STOPPED` is not a position, `HOME` is not evidence of calibration, and a noninterrupted command exit is not proof of homing success. Reference failures never silently set zero. A deliberately assumed position remains available, but is disabled-only, explicitly confirmed and distinctly logged.

- `atGoal()` means the active mechanism goal is achieved using healthy **measured** feedback and appropriate velocity tolerance. It is false when stopped.
- Coordinated readiness combines mechanism goals with targeting/other prerequisites. It is not an alias for one mechanism's `atGoal()`.
- A low-motion predicate, if added, should be `isStopped()` and based on measurements—not `mode == STOPPED`.

### Stop versus hold

`stop()` immediately writes zero and clears the active control mode. Disabled periodic also stops; a stale request is not automatically restored after recovery/re-enable. A referenced position may remain calibrated through a normal disable, but feedback failure invalidates the Elevator's relative-position reference.

`hold()` explicitly requests the current trustworthy position. A cooperative action keeps requesting goals while it is scheduled and its end lambda removes power. **Zero voltage is not a safe load-bearing hold.** Elevator/arm brake mode, mechanical restraint and safe disable behavior must be qualified physically. Add a deliberate default hold command only after reviewing its ownership and disable implications.

### Input/output boundary

IO owns hardware acquisition and low-level transport/configuration. The subsystem owns goals, controllers, reference validity and mechanism guards. The examples use software control so that real/sim/replay execute the same logic. Other hardware loops may be added with equivalent safety and logging contracts.

- Do not hide invalid reads by retaining the previous value and claiming it is healthy.
- Log connection/configuration state and explicit fault reasons.
- Do not use inputs until after `Logger.processInputs`; replay overwrites the cache there.
- Apply finite checks, enable/health checks, voltage caps and directional limits before **every** output path.
- PID/feedforward state is reset on a new control mode, not on every repeated target request.
- Mode transitions, interruption and cleanup must not leave a previous motor demand running.

REV inputs include getter status, raw fault/warning bits, sensor-warning fault and runtime reset indication. Startup configuration clears the startup reset warning once; control loops never clear runtime warnings automatically. These reported faults/resets inhibit output, and a relative-position reference is invalidated. Status still reflects the vendor getter/firmware result: it does not provide an independently verified acquisition timestamp for every cached signal or prove detection of every wiring failure; do not label it a full freshness guarantee. CTRE gyro/absolute status includes a latency check. Add measured reset/freshness diagnostics when hardware testing shows a need; do not invent a successful health bit. A relative encoder/controller reset requires re-reference.

## Units, configuration and tuning

Use WPILib units at mechanism API boundaries. Use SI primitives with suffixes (`Rad`, `Meters`, `Mps`, `Seconds`, `Volts`) in logs, IO and controller math. Keep per-mechanism constants by the mechanism; shared chassis/field/runtime configuration lives under `config/`. Native Spark rotations and RPM are converted at the IO boundary.

Only `SIM` selects simulation gains. `REPLAY` selects real gains and no-op IO. This is intentionally different from `RobotBase.isSimulation()`.

`TunableInput` provides a logged number, finite/range validation and changed-value application. It is a gain/configuration helper, **not authorization to move a motor**. Keep tuning disabled by default. Do not persist Spark configuration each loop: startup reset/persist and runtime nonpersistent updates are separate operations and their results are checked.

## Command ownership and actions

Commands access subsystems through `Robot.*`. Every actuator written needs a requirement and an interruption/normal-end policy. Reading pose/sensors does not require the subsystem. If future targeting overlays driver heading, explicitly arbitrate drive control; do not let two commands write drive outputs independently or claim drive solely because they read pose.

- **Mechanism request** (`Robot.elevator.requestGoal(...)`, `Robot.roller.requestVelocity(...)`) sets one mechanism's state; commands in `subsystems/*` wrap a single mechanism (`homeCommand()`, `velocityCommand()`).
- **Coordinated action** (`commands/actions/Shoot.java`, `commands/actions/Stow.java`) moves several mechanisms together, declares each as a requirement and cleans up on end.
- **Operator command** (`commands/OperatorCommands.java`) is a manual override or software stop.

Use standard WPILib compositions and named actions instead of inline parallel groups in bindings. Native Choreo routines schedule their actions; bind through the session's ownership helpers so cancellation cleans up every action without claiming all children's requirements in the supervisor. Do not schedule hidden child actions from compositions or mechanism callbacks. See [the autonomous guide](AUTONOMOUS.md) for arrival phases and requirement-union pitfalls.

Reuse WPILib helpers first. Extract repeated logic only when its **contract** matches:

- `MiscUtils`: stateless finite checks, safe clamps, directional limits, goal/angle math.
- `SparkUtils`: vendor-specific configuration and validated reads.
- `TunableInput`: logged bounded tuning.
- `AbsolutePositionResolver` / `ChineseRemainder`: reconstruction and exact integer math.
- `ShotReadiness`: shared coordinated shot policy.
- `testing/`: fake IO, HAL/time/scheduler fixtures; never in production sources.

A few explicit lines repeated across Arm and Elevator are preferable to a configurable superclass that obscures units, homing and safety. Do not duplicate a proven helper under another mechanism's name.

## Drive, pose estimation and vision

Four REV drive/turn pairs use CANcoders for module steering angle and a Pigeon gyro on the drive CAN bus. Hardware calibration is explicitly unset. Drivetrain inputs are all processed before odometry/control. APIs distinguish robot-relative and field-relative speeds.

On real hardware a notifier samples wheel positions and gyro yaw near **100 Hz** into a coherent, timestamped row buffer; the 20 ms robot loop and simulation use the same subsystem at their own rate. Rows are captured under one lock, drained in order up to the loop's replayable timestamp, and logged as `Drive/Odometry` (`Count`, `Samples`) so replay consumes exactly the recorded samples. A row with any invalid, repeated or out-of-tolerance signal is skipped whole; a gap rebaselines rather than inventing motion.

`PoseEstimation` owns the `SwerveDrivePoseEstimator`, the last applied sample and the bounded camera queue. `Drive` feeds it wheel/gyro observations and exposes the estimate through `getPose()`; it never owns the estimate itself. A pose reset stops outputs, resets the estimator, resets the simulation-only ground-truth odometry and the auto controllers, and holds the requested pose until a fresh baseline arrives or its age expires. `getSimulationGroundTruth()` is valid only in simulation.

Vision enters that bounded queue through uncertainty and timestamp validation and is fused after the pending odometry batch; invalid values are rejected. Single-tag angular uncertainty may be positive infinity (ignore that heading measurement). Vision logs camera health, timestamp fallback/version warnings, accepted/rejected poses and rejection reasons. Camera simulation takes the independent wheel/gyro odometry ground truth, **not the vision-corrected estimator**, to avoid feeding the estimator back into its own camera simulation. It is an approximate control-development model, not contact/slip/driver-practice fidelity. Replay only consumes the logged samples; it never resamples hardware.

## Lifecycle and logs

`disabledInit`, autonomous exit, teleop initialization and utility initialization cancel the owned autonomous and/or stop outputs appropriately. Subsystems independently guard disabled outputs. The example teleop drive default refuses to drive outside teleop.

AdvantageKit records inputs, goals, modes, measured state, setpoints, guarded output voltage and faults. Real logs go to `/home/systemcore/logs`; build metadata is generated under `build/`, not checked into source. `LoggedTracer` resets every loop. REV `StatusLogger` (a separate `.revlog`) and optional power-distribution logging start only in real mode; replay does not connect vendor hardware.

For process-wide Logger startup/replay, use a fresh JVM. Do not reset its private state with reflection just to make repeated JUnit setup work.
