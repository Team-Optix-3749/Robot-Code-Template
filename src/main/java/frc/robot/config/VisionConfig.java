package frc.robot.config;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Transform3d;

/** Select the current field and measured camera transforms; no camera is enabled by default. */
public final class VisionConfig {
  private VisionConfig() {}

  public record CameraConfig(String name, Transform3d robotToCamera, double stdDevFactor) {
    public CameraConfig {
      if (name == null
          || name.isBlank()
          || robotToCamera == null
          || !Double.isFinite(stdDevFactor)
          || stdDevFactor <= 0) throw new IllegalArgumentException("Invalid camera config");
    }
  }

  public static final CameraConfig[] ENABLED_CAMERAS = {};
  public static final AprilTagFieldLayout APRILTAG_FIELD =
      AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);

  public static final class Rejection {
    public static final double MAX_SINGLE_TAG_AMBIGUITY = 0.3;
    public static final double MAX_AVG_TAG_DISTANCE_METERS = 8;
    public static final double MAX_Z_ERROR_METERS = 0.25;
    public static final double MAX_TILT_RADIANS = Math.toRadians(10);
    public static final double FIELD_BORDER_MARGIN_METERS = 0.5;
    public static final double MAX_TIMESTAMP_AGE_SECONDS = 1;
    public static final double MAX_TIMESTAMP_FUTURE_SECONDS = 0.02;
  }

  public static final class Health {
    public static final double RESULT_TIMEOUT_SECONDS = 1;
    public static final double TIMESTAMP_SKEW_TOLERANCE_SECONDS = 0.25;
    public static final double MAX_PLAUSIBLE_LATENCY_SECONDS = 0.5;
  }
}
