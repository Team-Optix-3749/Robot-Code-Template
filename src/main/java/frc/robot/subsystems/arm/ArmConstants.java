package frc.robot.subsystems.arm;

import frc.robot.config.RuntimeConfig.Mode;

public final class ArmConstants {
  private ArmConstants() {}

  public static final double MIN_RAD = -0.35, MAX_RAD = 1.57;
  public static final double GEAR_RATIO = 100;
  public static final double LENGTH_METERS = 0.5, MASS_KG = 3;
  public static final double INERTIA_KG_M2 = MASS_KG * LENGTH_METERS * LENGTH_METERS / 3;
  public static final double MAX_VOLTS = 6;
  public static final double MAX_VELOCITY_RAD_PER_SEC = 1.5, MAX_ACCEL_RAD_PER_SEC2 = 3;
  public static final double POSITION_TOLERANCE_RAD = 0.025, VELOCITY_TOLERANCE_RAD_PER_SEC = 0.08;
  public static final int CURRENT_LIMIT_AMPS = 30;
  public static final boolean INVERTED = false;
  public static final boolean ABSOLUTE_CALIBRATED = false;
  public static final double ABSOLUTE_ZERO_OFFSET_ROTATIONS = 0;
  public static final boolean ABSOLUTE_INVERTED = false;

  public static double kP(Mode mode) {
    return mode == Mode.SIM ? 12 : 8;
  }

  public static double kG(Mode mode) {
    return mode == Mode.SIM ? 0.13 : 0.15;
  }
}
