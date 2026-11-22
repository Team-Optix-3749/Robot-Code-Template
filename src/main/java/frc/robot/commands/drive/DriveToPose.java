package frc.robot.commands.drive;

import choreo.util.ChoreoAllianceFlipUtil;
import com.pathplanner.lib.commands.PathfindingCommand;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.WrapperCommand;
import frc.robot.Robot;
import frc.robot.auto.Navigation;
import frc.robot.config.AutoDriveConfig;
import frc.robot.config.NavigationConfig;
import frc.robot.utils.HolonomicAutoController;
import java.util.Set;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

/** Native PathPlanner navigation → bounded local recovery/settling → stop. Requires ONLY drive. */
public final class DriveToPose extends WrapperCommand {
  public enum Result {
    IDLE,
    RUNNING,
    SUCCEEDED,
    FAILED,
    INTERRUPTED
  }

  private final State state;

  public DriveToPose(Navigation navigation, Supplier<Pose2d> target, boolean allianceRelative) {
    this(new State(navigation, target, allianceRelative));
  }

  private DriveToPose(State state) {
    super(Commands.defer(state::build, Set.of(Robot.drive)));
    this.state = state;
    setName("Navigate, align and stop at pose");
  }

  public Result result() {
    return state.result;
  }

  public String failure() {
    return state.failure;
  }

  public Pose2d target() {
    return state.target;
  }

  @Override
  public void initialize() {
    state.result = Result.RUNNING;
    state.failure = "";
    state.started = Timer.getTimestamp();
    try {
      super.initialize();
    } catch (RuntimeException ex) {
      state.fail("Navigation initialization threw: " + ex);
    }
    state.log();
  }

  @Override
  public void execute() {
    if (state.result != Result.RUNNING) return;
    try {
      super.execute();
    } catch (RuntimeException ex) {
      state.fail("Navigation execution threw: " + ex);
    }
    state.log();
  }

  @Override
  public boolean isFinished() {
    if (state.result != Result.RUNNING) return true;
    try {
      return super.isFinished();
    } catch (RuntimeException ex) {
      state.fail("Navigation completion check threw: " + ex);
      return true;
    }
  }

  @Override
  public void end(boolean interrupted) {
    if (interrupted && state.result == Result.RUNNING) state.result = Result.INTERRUPTED;
    try {
      super.end(interrupted || state.result == Result.FAILED);
    } catch (RuntimeException ex) {
      state.fail("Navigation cleanup threw: " + ex);
    } finally {
      Robot.drive.stopModules();
      state.log();
    }
  }

  private static final class State {
    private final Navigation navigation;
    private final Supplier<Pose2d> supplier;
    private final boolean allianceRelative;
    private Pose2d target;
    private Result result = Result.IDLE;
    private String failure = "";
    private double started;

    State(Navigation navigation, Supplier<Pose2d> supplier, boolean allianceRelative) {
      this.navigation = java.util.Objects.requireNonNull(navigation);
      this.supplier = java.util.Objects.requireNonNull(supplier);
      this.allianceRelative = allianceRelative;
    }

    Command build() {
      target = supplier.get();
      if (!HolonomicAutoController.isFinite(target)) return refused("Non-finite navigation target");
      if (allianceRelative) {
        var alliance = DriverStation.getAlliance();
        if (alliance.isEmpty()) return refused("Alliance unknown for alliance-relative target");
        if (alliance.get() == DriverStation.Alliance.Red)
          target = ChoreoAllianceFlipUtil.flip(target);
      }
      if (!navigation.ready()) return refused(navigation.fault());
      if (!healthy() || DriverStation.isDisabled())
        return refused("Navigation requires healthy/enabled drivetrain feedback");
      // Use the library command directly: no global AutoBuilder or unwanted PathPlanner auto stack.
      Command navigate =
          new PathfindingCommand(
                  target,
                  NavigationConfig.CONSTRAINTS,
                  0.0,
                  Robot.drive::getPose,
                  Robot.drive::getChassisSpeeds,
                  (speeds, feedforwards) -> {
                    // The example drive uses its own velocity feedforward; do not double-apply
                    // forces.
                    if (result == Result.RUNNING && healthy()) {
                      if (!Robot.drive.driveRobotRelative(speeds))
                        fail("PathPlanner output rejected");
                    } else Robot.drive.stopModules();
                  },
                  new PPHolonomicDriveController(
                      new PIDConstants(AutoDriveConfig.TRANSLATION_KP),
                      new PIDConstants(AutoDriveConfig.ROTATION_KP)),
                  NavigationConfig.robotConfig(),
                  Robot.drive)
              .onlyWhile(this::navigationHealthy);
      var align = new AlignToPose(() -> target, this::fail);
      return Commands.sequence(
          navigate,
          align.onlyIf(() -> result == Result.RUNNING),
          Commands.runOnce(
              () -> {
                if (result == Result.RUNNING && align.result() == AlignToPose.Result.SUCCEEDED)
                  result = Result.SUCCEEDED;
              }));
    }

    private Command refused(String reason) {
      fail(reason);
      return Commands.none();
    }

    private boolean navigationHealthy() {
      if (result != Result.RUNNING) return false;
      if (!healthy() || DriverStation.isDisabled())
        fail("Navigation lost healthy/enabled drivetrain feedback");
      else if (Timer.getTimestamp() - started >= NavigationConfig.NAVIGATION_TIMEOUT_S)
        fail("Navigation timed out, including planner wait");
      return result == Result.RUNNING;
    }

    private boolean healthy() {
      var speed = Robot.drive.getChassisSpeeds();
      return Robot.drive.isHealthy()
          && HolonomicAutoController.isFinite(Robot.drive.getPose())
          && Double.isFinite(speed.vxMetersPerSecond)
          && Double.isFinite(speed.vyMetersPerSecond)
          && Double.isFinite(speed.omegaRadiansPerSecond);
    }

    void fail(String reason) {
      if (result == Result.FAILED) return;
      failure = reason;
      result = Result.FAILED;
      Robot.drive.stopModules();
      log();
    }

    void log() {
      Logger.recordOutput("Navigation/Result", result.toString());
      Logger.recordOutput("Navigation/Fault", failure);
      Logger.recordOutput("Navigation/ElapsedSeconds", Timer.getTimestamp() - started);
      if (target != null && HolonomicAutoController.isFinite(target))
        Logger.recordOutput("Navigation/Target", target);
    }
  }
}
