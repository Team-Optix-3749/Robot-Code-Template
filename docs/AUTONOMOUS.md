# Autonomous: Choreo routines and arrival recovery

**Choreo owns authored trajectories, loading/caching, splits, playback, alliance transforms and event triggers. PathPlanner is used only for runtime drive-to-pose navigation.** The template does not implement another planner, marker dispatcher, navgrid parser, trajectory validator or runtime retimer.

`AutoRoutineCommand` adds robot-specific lifetime/cleanup and result reporting around a native Choreo `AutoRoutine`. `AlignToPose` supplies the active recovery and measured arrival guarantee that playback completion alone does not provide. Standard WPILib sequences, conditionals and parallel groups handle command composition.

## A simple routine

Construct after `Robot.*` assignments, **while disabled**, so exports are loaded before autonomous begins:

```java
var auto = new AutoRoutineCommand("Leave");
var path = auto.trajectory("Leave");  // Native routine.trajectory(...)
auto.budget(AutoRoutineCommand.checkpointSeconds(path) + 0.2);
auto.start(Commands.sequence(
    auto.resetAtStart(path),
    auto.followAndSettle(path),
    auto.finish()));
return auto;
```

`Autos.exampleStraight()` is the complete desktop example. `AutoChooser` publishes plain logged names and keeps **Do nothing** as the default. It prepares commands on registration and rebuilds consumed commands in `disabledPeriodic()`, never by loading paths in `autonomousInit()`. `Robot` registers **Example straight (SIM ONLY)** only outside `REAL`; no driving choice is registered on real hardware by default.

A prepared session is single-use. Construct a fresh one for another run; the chooser does this while disabled. `context()` exposes the alliance snapshot, elapsed time, current action, result and failure reason.

## Arrival means recover, verify, then proceed

The default `followAndSettle(path)` sequence is:

1. Actively align to the segment's starting pose.
2. Run **native `AutoTrajectory.cmd()`**, including its native event timebase.
3. Actively correct to its final pose with bounded WPILib profiled controllers.
4. Require measured position, wrapped heading and low measured linear/angular velocity within tolerance for a dwell.
5. Stop drive and publish verified arrival.

Recovery is automatic, not an author-configured retry tree. It does **not** reset odometry, restart the entire routine or assume the robot arrived because time elapsed. The local correction distance and time are bounded; lost feedback, excessive distance or exhausted recovery time fail and stop the routine. It cannot search around an obstacle or detect contact. Author checkpoints with room for the configured correction, and physically qualify their corridors.

In Choreo, use **splits** for independently executable segments and **Stop Point constraints** at hard checkpoints. A split alone does not imply zero endpoint velocity. Constraints and generation checks belong in Choreo. There is no template `TrajectoryChecks` or silent runtime retiming; regenerate paths when the actual robot constraints change.

Native `done()` means **playback completed**, not arrival. Use `auto.arrived(path)` / `auto.onArrival(path, command)` for actions that must wait for verified arrival. These are latched after successful correction and do not depend on a one-cycle time pulse.

`auto.follow(path)` exposes native playback without stopping/settling for deliberately continuous handoffs. Do not use it as proof of arrival. Native Choreo's timer is not paused or replaced by a second template clock.

## Branch after arrival

The following uses editor-generated paths `Approach`, `RouteA`, and `RouteB`. Both branches must start at the authored approach endpoint. This is an example to adapt, not additional bundled routes:

```java
var auto = new AutoRoutineCommand("Choose after approach");
var approach = auto.trajectory("Approach", 0);
var a = auto.trajectory("RouteA", 0);
var b = auto.trajectory("RouteB", 0);

auto.budget(AutoRoutineCommand.checkpointSeconds(approach)
    + Math.max(AutoRoutineCommand.checkpointSeconds(a),
               AutoRoutineCommand.checkpointSeconds(b)) + 0.2);

auto.start(Commands.sequence(
    auto.resetAtStart(approach), auto.followAndSettle(approach)));

auto.onArrival(approach, Commands.either(
    Commands.sequence(auto.followAndSettle(a), auto.finish()),
    Commands.sequence(auto.followAndSettle(b), auto.finish()),
    () -> hasGamePiece())); // Evaluated ONCE when this conditional initializes, after arrival.
return auto;
```

A failed checkpoint never publishes arrival or evaluates the continuation. Review every possible route's pose/heading/velocity connections in Choreo and test both branch outcomes on both alliances. There is no custom branch graph or hidden sum of mutually exclusive paths.

Budget the common work plus the **longest possible branch**, including mechanism deadlines and correction allowances. `checkpointSeconds()` includes the segment's native duration plus a shared start/end recovery allowance. The runtime checkpoint deadline enforces that allowance. `AutoDriveConfig.MAX_PLANNED_DURATION_S` is 19.5 s from the 2026 baseline; the dimensions, field geometry and auto duration remain examples and must be replaced or qualified after kickoff.

## Native timed and spatial events

Use the native trajectory triggers directly:

```java
auto.event(path.atTime("prepareIntake"), "Prepare intake", 0.1,
    Commands.runOnce(() -> Robot.roller.requestVelocity(RadiansPerSecond.of(100)),
        Robot.roller));

auto.event(path.atPose("collectHere", 0.15, 0.10), "Collect at location", 1.0,
    Robot.roller.velocityCommand(RadiansPerSecond.of(100)).withTimeout(0.8));
```

- `atTime(...)` is appropriate for preparation that may begin before arrival.
- `atPose(...)` / `atTranslation(...)` detect measured location during playback; they do not stop the robot or correct a missed location.
- **Do not combine a one-cycle `atTime` pulse with `atPose` and expect a late arrival to fire.** Use an explicit checkpoint when the routine must wait.
- `done().and(atPose(...))` is not endpoint settling: native pose triggers are gated by trajectory activity.
- Native split extraction can include a shared boundary event in both adjacent splits. Give critical actions one owner, preferably a between-segment arrival continuation.
- Use Choreo diagnostics/generated references for names and export issues, not a second template marker vocabulary.

`auto.event` binds an owned command to the supplied native trigger. Events may control mechanisms, not compete for drive. Keep callback work nonblocking; use ordinary commands for ongoing actions.

## Mechanism ownership and cleanup

Native trajectories and events are scheduled by Choreo. The supervisor **does not claim their actuator requirements**, since that would conflict with its own children. It tracks only this session's independently scheduled commands and cancels them on failure, completion, interruption or mode change. It never calls `routine.kill()` / `cancelAll()` to stop a routine, since Choreo's `kill()` also cancels unrelated commands.

- Use `auto.start`, `auto.onArrival`, `auto.event`, or `auto.own(command)` when binding an independently scheduled command to a native trigger.
- Use `auto.action(label, positiveDeadline, command)` for bounded nested actions. A deadline is failure, not permission to continue.
- Finish successful terminal branches with `auto.finish()`; an idle gap between events is not success.
- Commands must declare every actuator they write and clean up on end. Undeclared outputs or privately scheduled children cannot be tracked safely.
- A command conflict interrupts the owned action and fails the session rather than silently dropping part of the routine.

**WPILib sequences/conditionals claim the union of their children's requirements.** Do not put an entire future mechanism sequence in the same composition as a path and then independently schedule an event for that mechanism. Use arrival phases so the driving composition releases its requirements first:

```java
auto.start(Commands.sequence(auto.resetAtStart(path), auto.followAndSettle(path)));
auto.onArrival(path, Commands.sequence(
    auto.action("Shoot", 5.5, new frc.robot.commands.actions.Shoot(1.0, auto.context()::fail)),
    auto.finish()));
```

`frc.robot.commands.actions.Shoot` still uses the shared measured readiness/dwell policy. Initial readiness timeout never enables feed; readiness loss immediately pauses normal feed. Force feed remains a separate explicit operator action, not autonomous recovery.

## Drivetrain-only drive-to-pose

After startup:

```java
Command go = Robot.navigation.driveToPose(
    new Pose2d(3.0, 2.0, Rotation2d.fromDegrees(90)));

// Or read a selected target when the command initializes:
Command selected = Robot.navigation.driveToPose(() -> selectedFieldPose());
```

This command requires **only `Robot.drive`**. It reads the current robot state at initialization, runs native PathPlanner `PathfindingCommand`, aligns using the same recovery policy, verifies measured arrival, then stops. It does not reset pose, control mechanisms, or import PathPlanner's autonomous/event/chooser stack. Result/failure are available on `DriveToPose` and in `Navigation/...` logs. When composing navigation into an auto, propagate a failed result to `auto.context().fail(...)`; a finished command alone is not proof of successful navigation.

Raw PathPlanner pathfinding may finish within 0.5 m without correcting rotation, or finish by trajectory time. The final alignment is intentional and tests include these nearby-target cases. Planner wait/navigation and final correction have bounded deadlines; cancellation always stops drive. The target rotation is robot facing, not a required direction of approach. Use an intermediate approach pose when approach direction matters.

Absolute targets use the global **blue-origin field frame** and are never alliance-flipped. `driveToAlliancePose(() -> blueAuthoredPose)` flips once at initialization, refusing unknown alliance. Choreo and PathPlanner use the explicit 2026 REBUILT welded field and its rotational symmetry as the desktop reference; replace and qualify the field, dimensions and game timing after kickoff.

PathPlanner owns its normal GUI configuration, navgrid loading and pathfinding. Configure field obstacles/clearance in the PathPlanner GUI when needed; the template does **not** ship or parse a custom navgrid. This does not make navigation collision-proof or provide automatic robot detection. Qualify actual field configuration, bumpers/mechanism clearance, model parameters and approach corridors before use.

`NavigationConfig` contains example mass, inertia, friction and module model values. `HARDWARE_QUALIFIED` defaults false. Real drive calibration/device enables remain independently disabled. `Robot.navigation.warmup()` exposes PathPlanner's optional native warmup, disabled-only and skipped during replay; don't overlap warmup with navigation.

The drive retains its own measured velocity PID/feedforward. Native PathPlanner force feedforwards are not blindly added a second time; adding force-based output needs a correctly signed, qualified drivetrain implementation.

## Replay and qualification

`LoggedPathfinder` adapts the AdvantageKit-compatible adapter linked from PathPlanner's documentation. It logs asynchronous path availability and generated points. Replay restores those results and **does not construct a LocalADStar planner or start its thread**. Complete native-planner recording/replay runs in fresh JVMs; ordinary control tests use a deterministic fake planner without replacing PathPlanner's trajectory generation/controller.

Chooser names are plain routine names, not evidence labels. The analytic `ExampleStraight` is desktop-only. The pinned 2026 `SweepNFill` tests native playback, events and settling on both alliances, not old seasonal mechanisms. Record physical evidence using [BRINGUP.md](BRINGUP.md).

Library references: [Choreo AutoFactory/routines](https://choreo.autos/choreolib/auto-factory/), [Choreo editing](https://choreo.autos/usage/editing-paths/), [PathPlanner pathfinding](https://pathplanner.dev/pplib-pathfinding.html), [WPILib command compositions](https://docs.wpilib.org/en/stable/docs/software/commandbased/command-compositions.html).
