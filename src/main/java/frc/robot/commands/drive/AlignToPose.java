package frc.robot.commands.drive;

import frc.robot.Robot;
import frc.robot.config.AutoDriveConfig;
import frc.robot.subsystems.drive.Drive;
import frc.robot.utils.HolonomicAutoController;
import java.util.Objects;
import java.util.function.Consumer;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.util.MathUtil;
import org.wpilib.system.Timer;

/** Active, bounded local recovery, not a waitUntil(pose). Does not navigate around obstacles. */
public final class AlignToPose extends Command {
  public enum Result {
    IDLE,
    RUNNING,
    SUCCEEDED,
    FAILED,
    INTERRUPTED
  }

  private final Drive drive = Objects.requireNonNull(Robot.drive);
  private final Supplier<Pose2d> goal;
  private final Consumer<String> fail;
  private final ProfiledPIDController x = translationController(), y = translationController();
  private final ProfiledPIDController heading =
      new ProfiledPIDController(
          AutoDriveConfig.ROTATION_KP,
          0,
          0,
          new TrapezoidProfile.Constraints(
              AutoDriveConfig.LOCAL_OMEGA_RADPS, AutoDriveConfig.LOCAL_ALPHA_RADPS2));
  private Pose2d target;
  private double start, settledSince;
  private Result result = Result.IDLE;

  /** The authored checkpoint or planned endpoint must permit a small local correction. */
  public AlignToPose(Supplier<Pose2d> goal, Consumer<String> fail) {
    this.goal = Objects.requireNonNull(goal);
    this.fail = Objects.requireNonNull(fail);
    heading.enableContinuousInput(-Math.PI, Math.PI);
    addRequirements(drive);
    setName("Recover and settle at pose");
  }

  private static ProfiledPIDController translationController() {
    return new ProfiledPIDController(
        AutoDriveConfig.TRANSLATION_KP,
        0,
        0,
        new TrapezoidProfile.Constraints(
            AutoDriveConfig.LOCAL_SPEED_MPS, AutoDriveConfig.LOCAL_ACCEL_MPS2));
  }

  @Override
  public void initialize() {
    result = Result.RUNNING;
    start = Timer.getTimestamp();
    settledSince = Double.NaN;
    target = goal.get(); // Snapshot once, not a moving target or an odometry reset.
    if (!HolonomicAutoController.isFinite(target) || !healthy()) {
      fault("Invalid alignment target or drivetrain feedback");
      return;
    }
    var pose = drive.getPose();
    var speed = drive.getChassisSpeeds().toFieldRelative(pose.getRotation());
    x.reset(pose.getX(), speed.vx);
    y.reset(pose.getY(), speed.vy);
    heading.reset(pose.getRotation().getRadians(), speed.omega);
    checkCorridor();
  }

  @Override
  public void execute() {
    if (result != Result.RUNNING) return;
    if (!healthy() || RobotState.isDisabled()) {
      fault("Alignment lost healthy/enabled drivetrain feedback");
      return;
    }
    if (!checkCorridor()) return;
    var pose = drive.getPose();
    var speed = drive.getChassisSpeeds();
    double error = pose.getTranslation().getDistance(target.getTranslation());
    double angleError =
        Math.abs(
            MathUtil.angleModulus(target.getRotation().minus(pose.getRotation()).getRadians()));
    boolean arrived =
        error <= AutoDriveConfig.POSITION_TOLERANCE_M
            && angleError <= AutoDriveConfig.HEADING_TOLERANCE_RAD
            && Math.hypot(speed.vx, speed.vy) <= AutoDriveConfig.STOP_SPEED_MPS
            && Math.abs(speed.omega) <= AutoDriveConfig.STOP_OMEGA_RADPS;
    double now = Timer.getTimestamp();
    if (arrived) {
      if (Double.isNaN(settledSince)) settledSince = now;
      if (now - settledSince >= AutoDriveConfig.SETTLE_DWELL_S) {
        result = Result.SUCCEEDED;
        drive.stopModules();
        log(error, angleError);
        return;
      }
    } else settledSince = Double.NaN;
    if (now - start >= AutoDriveConfig.RECOVERY_TIMEOUT_S) {
      fault("Pose recovery timed out before measured arrival");
      return;
    }
    double vx = x.calculate(pose.getX(), target.getX()) + x.getSetpoint().velocity;
    double vy = y.calculate(pose.getY(), target.getY()) + y.getSetpoint().velocity;
    double norm = Math.hypot(vx, vy);
    double scale =
        norm > AutoDriveConfig.LOCAL_SPEED_MPS ? AutoDriveConfig.LOCAL_SPEED_MPS / norm : 1;
    double omega =
        heading.calculate(pose.getRotation().getRadians(), target.getRotation().getRadians())
            + heading.getSetpoint().velocity;
    if (!drive.driveFieldRelative(
        vx * scale,
        vy * scale,
        Math.clamp(omega, -AutoDriveConfig.LOCAL_OMEGA_RADPS, AutoDriveConfig.LOCAL_OMEGA_RADPS)))
      fault("Alignment output rejected");
    log(error, angleError);
  }

  private boolean checkCorridor() {
    if (drive.getPose().getTranslation().getDistance(target.getTranslation())
        > AutoDriveConfig.MAX_LOCAL_RECOVERY_M) {
      fault("Pose is outside the safe local recovery corridor");
      return false;
    }
    return true;
  }

  private boolean healthy() {
    var speed = drive.getChassisSpeeds();
    return drive.isHealthy()
        && HolonomicAutoController.isFinite(drive.getPose())
        && Double.isFinite(speed.vx)
        && Double.isFinite(speed.vy)
        && Double.isFinite(speed.omega);
  }

  private void fault(String reason) {
    result = Result.FAILED;
    drive.stopModules();
    Logger.recordOutput("Auto/Arrival/Fault", reason);
    fail.accept(reason);
  }

  private void log(double positionError, double headingError) {
    Logger.recordOutput("Auto/Arrival/Target", target);
    Logger.recordOutput("Auto/Arrival/PositionErrorM", positionError);
    Logger.recordOutput("Auto/Arrival/HeadingErrorRad", headingError);
    Logger.recordOutput("Auto/Arrival/Result", result.toString());
  }

  public Result result() {
    return result;
  }

  @Override
  public boolean isFinished() {
    return result != Result.RUNNING;
  }

  @Override
  public void end(boolean interrupted) {
    if (interrupted && result == Result.RUNNING) result = Result.INTERRUPTED;
    drive.stopModules();
    Logger.recordOutput("Auto/Arrival/Result", result.toString());
  }
}
