package frc.robot.subsystems.vision;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.math.geometry.Pose3d;

public interface VisionIO extends AutoCloseable {
  enum PoseObservationType {
    MULTI_TAG,
    SINGLE_TAG
  }

  record PoseObservation(
      double timestampSeconds,
      Pose3d robotPose,
      double ambiguity,
      int tagCount,
      double averageTagDistanceMeters,
      PoseObservationType type) {}

  @AutoLog
  class VisionInputs {
    public boolean connected;
    public int unreadResultCount;
    public double latestResultTimestampSeconds;
    public int[] visibleTagIds = new int[0];
    public PoseObservation[] poseObservations = new PoseObservation[0];
    public double secondsSinceLastResult = Double.POSITIVE_INFINITY;
    public double lastTimestampSkewSeconds;
    public boolean timestampFallbackActive;
    public String coprocessorVersion = "";
  }

  default void updateInputs(VisionInputs inputs) {}

  @Override
  default void close() {}
}
