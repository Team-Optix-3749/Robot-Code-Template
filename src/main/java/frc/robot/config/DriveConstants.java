package frc.robot.config;

import edu.wpi.first.math.geometry.Translation2d;

/**
 * Generic square REV/CANcoder swerve. None of these example calibrations are hardware-qualified.
 */
public final class DriveConstants {
  private DriveConstants() {}

  public static final boolean CALIBRATED = false;
  public static final double TRACK_WIDTH_METERS = 0.58, WHEELBASE_METERS = 0.58;
  public static final double WHEEL_RADIUS_METERS = 0.0508;
  public static final double DRIVE_GEAR_RATIO = 6.75, TURN_GEAR_RATIO = 12.8;
  public static final double MAX_SPEED_MPS = 3.5, MAX_ACCEL_MPS2 = 3.0, MAX_OMEGA_RADPS = 6.0;
  public static final boolean[] DRIVE_INVERTED = {false, false, false, false};
  public static final boolean[] TURN_INVERTED = {false, false, false, false};
  public static final boolean[] CANCODER_INVERTED = {false, false, false, false};
  public static final double[] ABSOLUTE_OFFSETS_ROTATIONS = {0, 0, 0, 0};
  public static final int DRIVE_CURRENT_LIMIT_AMPS = 40, TURN_CURRENT_LIMIT_AMPS = 20;
  public static final double MAX_SIGNAL_LATENCY_SECONDS = 0.1;
  public static final Translation2d[] MODULE_TRANSLATIONS = {
    new Translation2d(WHEELBASE_METERS / 2, TRACK_WIDTH_METERS / 2),
    new Translation2d(WHEELBASE_METERS / 2, -TRACK_WIDTH_METERS / 2),
    new Translation2d(-WHEELBASE_METERS / 2, TRACK_WIDTH_METERS / 2),
    new Translation2d(-WHEELBASE_METERS / 2, -TRACK_WIDTH_METERS / 2)
  };

  public static double driveKP(RuntimeConfig.Mode mode) {
    return mode == RuntimeConfig.Mode.SIM ? 2 : 1;
  }

  public static double driveKV(RuntimeConfig.Mode mode) {
    return mode == RuntimeConfig.Mode.SIM ? 2.5 : 2.5;
  }

  public static double turnKP(RuntimeConfig.Mode mode) {
    return mode == RuntimeConfig.Mode.SIM ? 7 : 5;
  }
}
