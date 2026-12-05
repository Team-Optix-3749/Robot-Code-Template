package frc.robot.utils;

import choreo.trajectory.SwerveSample;
import frc.robot.config.AutoDriveConfig;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/** Field velocity feedforward plus pose PID; the path supplies the motion profile. */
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
  public ChassisVelocities calculate(Pose2d measured, SwerveSample target) {
    if (!isFinite(measured) || !isFinite(target)) {
      reset();
      return new ChassisVelocities();
    }
    double vx = target.vx + x.calculate(measured.getX(), target.x);
    double vy = target.vy + y.calculate(measured.getY(), target.y);
    double omega =
        target.omega + heading.calculate(measured.getRotation().getRadians(), target.heading);
    if (!Double.isFinite(vx) || !Double.isFinite(vy) || !Double.isFinite(omega)) {
      reset();
      return new ChassisVelocities();
    }
    double magnitude = Math.hypot(vx, vy);
    if (magnitude > AutoDriveConfig.MAX_SPEED_MPS) {
      vx *= AutoDriveConfig.MAX_SPEED_MPS / magnitude;
      vy *= AutoDriveConfig.MAX_SPEED_MPS / magnitude;
    }
    omega = Math.clamp(omega, -AutoDriveConfig.MAX_OMEGA_RADPS, AutoDriveConfig.MAX_OMEGA_RADPS);
    return new ChassisVelocities(vx, vy, omega).toRobotRelative(measured.getRotation());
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
