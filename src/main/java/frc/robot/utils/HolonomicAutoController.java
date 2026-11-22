package frc.robot.utils;

import choreo.trajectory.SwerveSample;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.config.AutoDriveConfig;

/**
 * Field velocity feedforward plus ordinary pose PID. The path already supplies its motion profile.
 */
public final class HolonomicAutoController {
  private final PIDController x = new PIDController(AutoDriveConfig.TRANSLATION_KP, 0, 0);
  private final PIDController y = new PIDController(AutoDriveConfig.TRANSLATION_KP, 0, 0);
  private final PIDController heading = new PIDController(AutoDriveConfig.ROTATION_KP, 0, 0);

  public HolonomicAutoController() {
    heading.enableContinuousInput(-Math.PI, Math.PI);
  }

  public void reset() {
    x.reset();
    y.reset();
    heading.reset();
  }

  /** Returns finite, bounded robot-relative speeds. Invalid inputs produce a stopped request. */
  public ChassisSpeeds calculate(Pose2d measured, SwerveSample target) {
    if (!isFinite(measured) || !isFinite(target)) {
      reset();
      return new ChassisSpeeds();
    }
    double vx = target.vx + x.calculate(measured.getX(), target.x);
    double vy = target.vy + y.calculate(measured.getY(), target.y);
    double omega =
        target.omega + heading.calculate(measured.getRotation().getRadians(), target.heading);
    if (!Double.isFinite(vx) || !Double.isFinite(vy) || !Double.isFinite(omega)) {
      reset();
      return new ChassisSpeeds();
    }
    double magnitude = Math.hypot(vx, vy);
    if (magnitude > AutoDriveConfig.MAX_SPEED_MPS) {
      vx *= AutoDriveConfig.MAX_SPEED_MPS / magnitude;
      vy *= AutoDriveConfig.MAX_SPEED_MPS / magnitude;
    }
    omega =
        MathUtil.clamp(omega, -AutoDriveConfig.MAX_OMEGA_RADPS, AutoDriveConfig.MAX_OMEGA_RADPS);
    return ChassisSpeeds.fromFieldRelativeSpeeds(vx, vy, omega, measured.getRotation());
  }

  public static boolean isFinite(Pose2d pose) {
    return pose != null
        && Double.isFinite(pose.getX())
        && Double.isFinite(pose.getY())
        && Double.isFinite(pose.getRotation().getRadians());
  }

  public static boolean isFinite(SwerveSample sample) {
    if (sample == null) return false;
    for (double v :
        new double[] {
          sample.t,
          sample.x,
          sample.y,
          sample.heading,
          sample.vx,
          sample.vy,
          sample.omega,
          sample.ax,
          sample.ay,
          sample.alpha
        }) {
      if (!Double.isFinite(v)) return false;
    }
    for (double[] forces : new double[][] {sample.moduleForcesX(), sample.moduleForcesY()}) {
      if (forces == null || forces.length != 4) return false;
      for (double force : forces) if (!Double.isFinite(force)) return false;
    }
    return true;
  }
}
