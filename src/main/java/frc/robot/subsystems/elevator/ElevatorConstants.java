package frc.robot.subsystems.elevator;

import frc.robot.config.RuntimeConfig.Mode;

public final class ElevatorConstants {
  private ElevatorConstants() {}

  public static final double MIN_METERS = 0, MAX_METERS = 1.2;
  public static final double GEAR_RATIO = 12;
  public static final double DRUM_RADIUS_METERS = 0.025;
  public static final double MASS_KG = 5;
  public static final double MAX_VOLTS = 6;
  public static final double HOMING_VOLTS = -1.2;
  public static final double HOMING_TIMEOUT_SECONDS = 3;
  public static final double MAX_VELOCITY_MPS = 0.6, MAX_ACCEL_MPS2 = 1.2;
  public static final double POSITION_TOLERANCE_METERS = 0.015, VELOCITY_TOLERANCE_MPS = 0.05;
  public static final int CURRENT_LIMIT_AMPS = 30;
  public static final boolean INVERTED = false;

  public static double kP(Mode mode) {
    return mode == Mode.SIM ? 24 : 18;
  }

  public static double kG(Mode mode) {
    return mode == Mode.SIM ? 0.275 : 0.3;
  }
}
