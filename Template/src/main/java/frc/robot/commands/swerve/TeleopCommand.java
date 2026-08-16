package frc.robot.commands.swerve;

import static edu.wpi.first.units.Units.*;
import edu.wpi.first.units.measure.*;

import java.util.function.DoubleSupplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Robot;
import frc.robot.subsystems.swerve.SwerveConstants;
import frc.robot.RobotConfig.Input;
import frc.robot.utils.MiscUtils;

/**
 * Default driver control for the swerve. Shapes joystick inputs, applies slew
 * rate limiting, and supports robot-relative mode when requested.
 */
public class TeleopCommand extends Command {
  private final DoubleSupplier xSupplier;
  private final DoubleSupplier ySupplier;
  private final DoubleSupplier turnSupplier;
  // private final BooleanSupplier slowModeSupplier;

  public TeleopCommand(
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier,
      DoubleSupplier turnSupplier) {
    this.xSupplier = xSupplier;
    this.ySupplier = ySupplier;
    this.turnSupplier = turnSupplier;
    addRequirements(Robot.swerve);
  }

  @Override
  public void initialize() {
  }

  @Override
  public void execute() {
    // controller x and y is "field relative" we have to make it "driver relative"
    // (basically x is y and y is x)
    // turn is also flipped
    double xInput = applyExpo(ySupplier.getAsDouble(), Input.TRANSLATE_EXPO);
    double yInput = applyExpo(xSupplier.getAsDouble(), Input.TRANSLATE_EXPO);
    double omegaInput = applyExpo(-turnSupplier.getAsDouble(), Input.ROTATE_EXPO);

    double magnitude = Math.hypot(xInput, yInput);
    if (magnitude > 1.0) {
      xInput /= magnitude;
      yInput /= magnitude;
    }

    double vx = xInput * SwerveConstants.Control.MAX_VELOCITY.in(MetersPerSecond) * SwerveConstants.Control.SPEED_SCALE;
    double vy = yInput * SwerveConstants.Control.MAX_VELOCITY.in(MetersPerSecond) * SwerveConstants.Control.SPEED_SCALE;
    double omega = omegaInput * SwerveConstants.Control.MAX_ANGULAR_VELOCITY.in(RadiansPerSecond)
        * SwerveConstants.Control.SPEED_SCALE;

    double fieldVx = MiscUtils.isRedAlliance() ? vx : -vx;
    double fieldVy = MiscUtils.isRedAlliance() ? vy : -vy;

    ChassisSpeeds speeds = ChassisSpeeds.fromFieldRelativeSpeeds(
        fieldVx,
        fieldVy,
        omega,
        Robot.swerve.getRotation());

    Robot.swerve.driveFieldRelative(speeds);
  }

  @Override
  public void end(boolean interrupted) {
    Robot.swerve.driveFieldRelative(new ChassisSpeeds());
  }

  @Override
  public boolean isFinished() {
    return false;
  }

  private static double applyExpo(double value, double exponent) {
    double limited = MathUtil.clamp(value, -1.0, 1.0);
    double magnitude = Math.pow(Math.abs(limited), exponent);
    return Math.copySign(magnitude, limited);
  }
}
