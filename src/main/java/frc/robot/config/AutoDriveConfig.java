package frc.robot.config;

/** Autonomous limits. These example gains/limits still require physical qualification. */
public final class AutoDriveConfig {
  private AutoDriveConfig() {}

  public static final double MAX_SPEED_MPS = DriveConstants.MAX_SPEED_MPS;
  public static final double MAX_ACCEL_MPS2 = DriveConstants.MAX_ACCEL_MPS2;
  public static final double MAX_OMEGA_RADPS = DriveConstants.MAX_OMEGA_RADPS;
  public static final double MAX_ALPHA_RADPS2 = 30.0;
  public static final double TRANSLATION_KP = 2.0;
  public static final double ROTATION_KP = 4.0;
  public static final double POSITION_TOLERANCE_M = 0.07;
  public static final double HEADING_TOLERANCE_RAD = 0.06;
  public static final double STOP_SPEED_MPS = 0.12;
  public static final double STOP_OMEGA_RADPS = 0.20;
  public static final double SETTLE_DWELL_S = 0.15;
  public static final double LOCAL_SPEED_MPS = 1.0;
  public static final double LOCAL_ACCEL_MPS2 = 2.0;
  public static final double LOCAL_OMEGA_RADPS = 2.0;
  public static final double LOCAL_ALPHA_RADPS2 = 4.0;
  public static final double MAX_LOCAL_RECOVERY_M = 1.5;
  public static final double RECOVERY_TIMEOUT_S = 4.0;
  // Shared start/end correction allowance per segment; not four seconds on every scheduler tick.
  public static final double CHECKPOINT_ALLOWANCE_S = RECOVERY_TIMEOUT_S + 0.5;
  public static final double MAX_PLANNED_DURATION_S = 19.5;
  public static final int MAX_QUEUED_VISION_MEASUREMENTS = 128;
}
