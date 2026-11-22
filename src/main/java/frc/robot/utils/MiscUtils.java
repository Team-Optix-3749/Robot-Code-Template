package frc.robot.utils;

import edu.wpi.first.math.MathUtil;

/** Small, stateless helpers. Hardware, mechanism policy and test support do not belong here. */
public final class MiscUtils {
  private MiscUtils() {}

  public static boolean allFinite(double... values) {
    for (double value : values) if (!Double.isFinite(value)) return false;
    return true;
  }

  /** Invalid requests fail closed. Callers also report the invalid-input fault. */
  public static double voltageClamp(double volts, double limitVolts) {
    if (!allFinite(volts, limitVolts) || limitVolts < 0) return 0;
    return MathUtil.clamp(volts, -Math.min(limitVolts, 12), Math.min(limitVolts, 12));
  }

  public static double voltageClamp(double volts) {
    return voltageClamp(volts, 12);
  }

  /** Signed shortest-path error: target minus measured, in [-pi, pi]. */
  public static double angleErrorRadians(double target, double measured) {
    return MathUtil.angleModulus(target - measured);
  }

  public static boolean atGoal(
      double position,
      double target,
      double velocity,
      double positionTolerance,
      double velocityTolerance) {
    return allFinite(position, target, velocity, positionTolerance, velocityTolerance)
        && positionTolerance >= 0
        && velocityTolerance >= 0
        && Math.abs(target - position) <= positionTolerance
        && Math.abs(velocity) <= velocityTolerance;
  }

  /** Blocks outward motion, not recovery motion. Use only with a trustworthy position reference. */
  public static double applyDirectionalLimits(
      double volts, double position, double min, double max) {
    if (!allFinite(volts, position, min, max) || min >= max) return 0;
    return (position <= min && volts < 0) || (position >= max && volts > 0) ? 0 : volts;
  }

  public static double requirePositive(double value, String name) {
    if (!Double.isFinite(value) || value <= 0)
      throw new IllegalArgumentException(name + " must be positive and finite");
    return value;
  }

  public static double requireFinite(double value, String name) {
    if (!Double.isFinite(value)) throw new IllegalArgumentException(name + " must be finite");
    return value;
  }
}
