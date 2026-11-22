package frc.robot.auto;

import choreo.auto.AutoFactory;
import choreo.auto.AutoRoutine;
import choreo.auto.AutoTrajectory;
import choreo.trajectory.SwerveSample;
import choreo.util.ChoreoAllianceFlipUtil;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.WrapperCommand;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Robot;
import frc.robot.commands.drive.AlignToPose;
import frc.robot.config.AutoDriveConfig;
import frc.robot.utils.MiscUtils;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Set;
import org.littletonrobotics.junction.Logger;

/**
 * Small lifetime/safety boundary around a native Choreo event loop. Native commands own their own
 * requirements; this supervisor deliberately does NOT claim their actuators or run their
 * lifecycles. Construct/validate while disabled; each prepared session may be run once.
 */
public final class AutoRoutineCommand extends Command {
  private final AutoRunContext context;
  private final AutoFactory factory;
  private final AutoRoutine routine;
  private final Set<Command> running = new LinkedHashSet<>();
  private final java.util.Map<AutoTrajectory, Boolean> arrivals = new java.util.IdentityHashMap<>();
  private boolean active, complete, used, wired;
  private double plannedSeconds = Double.NaN;

  public AutoRoutineCommand(String name) {
    if (name == null || name.isBlank()) throw new IllegalArgumentException("Routine name required");
    context = new AutoRunContext(name);
    ChoreoAllianceFlipUtil.setYear(2026);
    factory =
        new AutoFactory(
            Robot.drive::getPose,
            pose -> {
              if (!Robot.drive.resetPose(pose))
                context.fail("Cannot reset pose with unavailable drive inputs");
            },
            (SwerveSample sample) -> {
              if (canRun()) Robot.drive.driveToSample(sample);
              else Robot.drive.stopModules();
            },
            true,
            Robot.drive,
            (path, starting) -> {
              Logger.recordOutput("Auto/Trajectory/Name", path.name());
              Logger.recordOutput("Auto/Trajectory/Active", starting);
              Logger.recordOutput(
                  "Auto/Trajectory/Poses", (context.flipped() ? path.flipped() : path).getPoses());
            });
    routine = factory.newRoutine(name);
    setName(name);
  }

  public AutoRoutine routine() {
    return routine;
  }

  public AutoRunContext context() {
    return context;
  }

  /** Native Choreo loading, caching, split handling and diagnostics. */
  public AutoTrajectory trajectory(String name) {
    return routine.trajectory(name);
  }

  public AutoTrajectory trajectory(String name, int split) {
    return routine.trajectory(name, split);
  }

  public AutoTrajectory trajectory(choreo.trajectory.Trajectory<SwerveSample> path) {
    return routine.trajectory(path);
  }

  public static double checkpointSeconds(AutoTrajectory path) {
    return path.getRawTrajectory().getTotalTime() + AutoDriveConfig.CHECKPOINT_ALLOWANCE_S;
  }

  /** Explicit worst executable route: common prefix + max(A, B), not the sum of both branches. */
  public void budget(double worstCaseSeconds) {
    MiscUtils.requirePositive(worstCaseSeconds, "Worst-case routine budget");
    plannedSeconds = worstCaseSeconds;
  }

  public List<String> validationErrors() {
    if (!wired) return List.of("No routine start binding");
    if (!Double.isFinite(plannedSeconds) || plannedSeconds >= AutoRunContext.MAX_SECONDS)
      return List.of("Declare a worst-case budget below " + AutoRunContext.MAX_SECONDS + "s");
    return List.of();
  }

  /** Reset only once at routine start. Never reset odometry to make recovery appear successful. */
  public Command resetAtStart(AutoTrajectory path) {
    // Avoid Choreo's resetOdometry() missing-pose branch calling routine.kill()/cancelAll().
    return action(
        "Initial pose reset",
        0.1,
        Commands.either(
            path.resetOdometry(),
            Commands.runOnce(() -> context.fail("Choreo has no initial pose to reset to")),
            () -> path.getInitialPose().isPresent()));
  }

  /**
   * Default stop-to-stop segment: active start correction, native playback, active endpoint
   * recovery.
   */
  public Command followAndSettle(AutoTrajectory path) {
    arrivals.put(path, false);
    return action(
            "Follow and arrive",
            checkpointSeconds(path),
            Commands.sequence(
                action(
                    "Align segment start",
                    AutoDriveConfig.RECOVERY_TIMEOUT_S + 0.1,
                    new AlignToPose(() -> path.getInitialPose().orElseThrow(), context::fail)),
                follow(path),
                action(
                    "Recover segment endpoint",
                    AutoDriveConfig.RECOVERY_TIMEOUT_S + 0.1,
                    new AlignToPose(() -> path.getFinalPose().orElseThrow(), context::fail))))
        .beforeStarting(() -> arrivals.put(path, false))
        .finallyDo(
            interrupted -> {
              if (!interrupted && !context.failed()) arrivals.put(path, true);
            });
  }

  /** Latched verified arrival, unlike native done(), which means only playback ended. */
  public Trigger arrived(AutoTrajectory path) {
    if (!arrivals.containsKey(path))
      throw new IllegalArgumentException("Create followAndSettle before binding arrival");
    return routine.observe(() -> canRun() && arrivals.get(path));
  }

  public void onArrival(AutoTrajectory path, Command continuation) {
    arrived(path).onTrue(own(continuation));
  }

  /** Continuous handoff escape hatch. Playback completion alone does NOT establish arrival. */
  public Command follow(AutoTrajectory path) {
    return action(
        "Choreo playback",
        path.getRawTrajectory().getTotalTime() + 0.1,
        path.cmd().beforeStarting(Robot.drive::resetAutoControllers));
  }

  /** Bounded child for WPILib sequences/either/parallel; failure never advances its sequence. */
  public Command action(String label, double deadlineSeconds, Command command) {
    return new AutoStage(context, label, deadlineSeconds, command);
  }

  /**
   * Mark the successful terminal step explicitly; idle gaps between native events are not success.
   */
  public Command finish() {
    return action("Complete", 0.1, Commands.runOnce(() -> complete = true));
  }

  public void start(Command command) {
    if (wired) throw new IllegalStateException("Only one start binding per routine");
    wired = true;
    routine.active().onTrue(own(command));
  }

  /**
   * Bind timed/spatial mechanism events using native Choreo triggers; no competing drive writes.
   */
  public void event(Trigger trigger, String label, double deadlineSeconds, Command command) {
    if (command.getRequirements().contains(Robot.drive))
      throw new IllegalArgumentException("Mechanism event may not also require drive");
    trigger.onTrue(own(action(label, deadlineSeconds, command)));
  }

  /**
   * Use for EVERY independently trigger-scheduled action, including branch/arrival continuations.
   * Nested commands use action() and standard WPILib compositions, not spawnCmd()/schedule().
   */
  public Command own(Command command) {
    var guarded = action(command.getName(), AutoRunContext.MAX_SECONDS, command);
    return new WrapperCommand(guarded) {
      private boolean started;

      @Override
      public void initialize() {
        started = canRun();
        if (!started) return; // Also inhibits a trigger queued just before session cancellation.
        running.add(this);
        super.initialize();
      }

      @Override
      public void execute() {
        if (started && canRun()) super.execute();
      }

      @Override
      public boolean isFinished() {
        return !started || !canRun() || super.isFinished();
      }

      @Override
      public void end(boolean interrupted) {
        try {
          if (started) super.end(interrupted || !canRun());
        } catch (RuntimeException ex) {
          context.fail("Action cleanup threw: " + ex);
        } finally {
          running.remove(this);
          if (interrupted && active && !context.failed() && !complete)
            context.fail("Routine action interrupted by a conflicting command: " + getName());
          started = false;
          if (context.failed()) Robot.stopAll();
        }
      }
    };
  }

  private boolean canRun() {
    if (!active || complete || context.failed() || !DriverStation.isAutonomousEnabled())
      return false;
    var alliance = DriverStation.getAlliance();
    if (alliance.isEmpty() || (alliance.get() == DriverStation.Alliance.Red) != context.flipped()) {
      context.fail("Alliance changed or became unknown during autonomous");
      return false;
    }
    if (!Robot.drive.isHealthy()) {
      context.fail("Drivetrain feedback unavailable");
      return false;
    }
    return true;
  }

  @Override
  public void initialize() {
    if (used) throw new IllegalStateException("Prepare a fresh routine while disabled");
    used = true;
    complete = false;
    active = true;
    running.clear();
    arrivals.replaceAll((path, arrived) -> false);
    routine.reset();
    context.begin();
    if (!validationErrors().isEmpty()) context.fail(String.join("; ", validationErrors()));
    canRun();
  }

  @Override
  public void execute() {
    if (context.elapsedSeconds() >= AutoRunContext.MAX_SECONDS) context.timeout();
    if (canRun()) {
      try {
        routine.poll();
      } catch (RuntimeException ex) {
        context.fail("Routine trigger threw: " + ex);
      }
    }
    context.log();
  }

  @Override
  public boolean isFinished() {
    return complete || context.failed() || !DriverStation.isAutonomousEnabled();
  }

  @Override
  public void end(boolean interrupted) {
    active = false; // Inhibit pending scheduler requests BEFORE cancelling active children.
    try {
      for (var command : List.copyOf(running)) command.cancel();
    } finally {
      running.clear();
      routine.reset(); // Do not call kill(): native kill() cancels unrelated robot commands too.
      Robot.stopAll();
      context.finish(interrupted || !complete || !DriverStation.isAutonomousEnabled());
    }
  }
}
