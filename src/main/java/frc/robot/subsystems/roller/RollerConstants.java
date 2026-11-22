package frc.robot.subsystems.roller;

import frc.robot.config.RuntimeConfig.Mode;

/** Example flywheel parameters. Characterize the actual mechanism before enabling hardware. */
public final class RollerConstants {
  private RollerConstants() {}

  public static final double GEAR_RATIO = 1.0;
  public static final int CURRENT_LIMIT_AMPS = 30;
  public static final boolean INVERTED = false;
  public static final double INERTIA_KG_M2 = 0.004;
  public static final double MAX_VELOCITY_RAD_PER_SEC = 450;
  public static final double MAX_VOLTS = 8;
  public static final double VELOCITY_TOLERANCE_RAD_PER_SEC = 5;

  public static double kP(Mode mode) {
    return mode == Mode.SIM ? 0.1 : 0.04;
  }

  public static double kV(Mode mode) {
    return mode == Mode.SIM ? 0.0202 : 0.022;
  }
}
