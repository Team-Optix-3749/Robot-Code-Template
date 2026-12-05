package frc.robot.subsystems.vision;

import frc.robot.config.RuntimeConfig;
import frc.robot.config.VisionConfig;
import frc.robot.config.VisionConfig.CameraConfig;
import frc.robot.subsystems.vision.VisionIO.PoseObservation;
import frc.robot.subsystems.vision.VisionIO.PoseObservationType;
import frc.robot.utils.MiscUtils;
import java.util.ArrayList;
import java.util.Optional;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.photonvision.PhotonVersion;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.system.Timer;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;

/** Logged observations, explicit rejection reasons, camera health and uncertainty-based fusion. */
public final class Vision extends SubsystemBase implements AutoCloseable {
  @FunctionalInterface
  public interface VisionConsumer {
    void accept(Pose2d pose, double timestamp, Matrix<N3, N1> stdDevs);
  }

  private final CameraConfig[] configs;
  private final VisionIO[] io;
  private final VisionInputsAutoLogged[] inputs;
  private final Alert[] healthAlerts;
  private final VisionConsumer consumer;
  private boolean enabled = true;

  public Vision(RuntimeConfig.Mode mode, VisionConsumer consumer, Supplier<Pose2d> groundTruth) {
    this(consumer, VisionConfig.ENABLED_CAMERAS, ioFor(mode, groundTruth));
  }

  private static VisionIO[] ioFor(RuntimeConfig.Mode mode, Supplier<Pose2d> groundTruth) {
    VisionIO[] io = new VisionIO[VisionConfig.ENABLED_CAMERAS.length];
    for (int i = 0; i < io.length; i++) {
      io[i] =
          switch (mode) {
            case REAL -> new PhotonVisionIO(VisionConfig.ENABLED_CAMERAS[i]);
            case SIM -> new PhotonVisionIOSim(VisionConfig.ENABLED_CAMERAS[i], groundTruth);
            case REPLAY -> new VisionIO() {};
          };
    }
    return io;
  }

  public Vision(VisionConsumer consumer, CameraConfig[] configs, VisionIO... io) {
    if (configs.length != io.length) throw new IllegalArgumentException("Camera/IO count mismatch");
    this.consumer = consumer;
    this.configs = configs.clone();
    this.io = io.clone();
    inputs = new VisionInputsAutoLogged[io.length];
    healthAlerts = new Alert[io.length];
    for (int i = 0; i < io.length; i++) {
      inputs[i] = new VisionInputsAutoLogged();
      healthAlerts[i] =
          new Alert(
              "Camera " + configs[i].name(),
              "Disconnected, stale, out of sync or version mismatch",
              Level.MEDIUM);
    }
  }

  public void setEnabled(boolean enabled) {
    this.enabled = enabled;
  }

  public boolean isEnabled() {
    return enabled;
  }

  @Override
  public void periodic() {
    for (int i = 0; i < io.length; i++) {
      io[i].updateInputs(inputs[i]);
      String path = "Vision/" + configs[i].name();
      Logger.processInputs(path, inputs[i]);
      var data = inputs[i];
      boolean versionMismatch =
          !data.coprocessorVersion.isEmpty()
              && !data.coprocessorVersion.equals(PhotonVersion.versionString);
      healthAlerts[i].set(
          !data.connected
              || !Double.isFinite(data.secondsSinceLastResult)
              || data.secondsSinceLastResult > VisionConfig.Health.RESULT_TIMEOUT_SECONDS
              || data.timestampFallbackActive
              || versionMismatch);
      var accepted = new ArrayList<Pose3d>();
      var rejected = new ArrayList<Pose3d>();
      String lastReason = "";
      for (var observation : data.poseObservations) {
        var reason = rejectionReason(observation, Timer.getTimestamp());
        if (!data.connected || reason.isPresent()) {
          lastReason = reason.orElse("Camera disconnected");
          if (observation != null && observation.robotPose() != null)
            rejected.add(observation.robotPose());
        } else {
          accepted.add(observation.robotPose());
          if (enabled)
            consumer.accept(
                observation.robotPose().toPose2d(),
                observation.timestampSeconds(),
                stdDevs(observation, configs[i]));
        }
      }
      Logger.recordOutput(path + "/AcceptedPoses", accepted.toArray(Pose3d[]::new));
      Logger.recordOutput(path + "/RejectedPoses", rejected.toArray(Pose3d[]::new));
      Logger.recordOutput(path + "/LastRejectionReason", lastReason);
      Logger.recordOutput(path + "/VersionMismatch", versionMismatch);
    }
    Logger.recordOutput("Vision/Enabled", enabled);
  }

  /** Pure validation seam: malformed observations must not pass comparisons against NaN. */
  public static Optional<String> rejectionReason(PoseObservation observation, double now) {
    if (observation == null || observation.robotPose() == null || observation.type() == null)
      return Optional.of("Missing observation/pose/type");
    var pose = observation.robotPose();
    if (!MiscUtils.allFinite(
        now,
        observation.timestampSeconds(),
        observation.ambiguity(),
        observation.averageTagDistanceMeters(),
        pose.getX(),
        pose.getY(),
        pose.getZ(),
        pose.getRotation().getX(),
        pose.getRotation().getY(),
        pose.getRotation().getZ())) return Optional.of("Non-finite observation");
    if (observation.tagCount() <= 0
        || observation.averageTagDistanceMeters() <= 0
        || observation.ambiguity() < 0) return Optional.of("Invalid tag count/distance/ambiguity");
    double age = now - observation.timestampSeconds();
    if (age > VisionConfig.Rejection.MAX_TIMESTAMP_AGE_SECONDS
        || age < -VisionConfig.Rejection.MAX_TIMESTAMP_FUTURE_SECONDS)
      return Optional.of("Timestamp outside fusion window");
    if (observation.type() == PoseObservationType.SINGLE_TAG
        && observation.ambiguity() > VisionConfig.Rejection.MAX_SINGLE_TAG_AMBIGUITY)
      return Optional.of("Single-tag ambiguity");
    if (observation.averageTagDistanceMeters() > VisionConfig.Rejection.MAX_AVG_TAG_DISTANCE_METERS)
      return Optional.of("Tags too far away");
    if (Math.abs(pose.getZ()) > VisionConfig.Rejection.MAX_Z_ERROR_METERS
        || Math.abs(pose.getRotation().getX()) > VisionConfig.Rejection.MAX_TILT_RADIANS
        || Math.abs(pose.getRotation().getY()) > VisionConfig.Rejection.MAX_TILT_RADIANS)
      return Optional.of("Robot height/tilt implausible");
    double margin = VisionConfig.Rejection.FIELD_BORDER_MARGIN_METERS;
    if (pose.getX() < -margin
        || pose.getX() > VisionConfig.APRILTAG_FIELD.getFieldLength() + margin
        || pose.getY() < -margin
        || pose.getY() > VisionConfig.APRILTAG_FIELD.getFieldWidth() + margin)
      return Optional.of("Outside field");
    return Optional.empty();
  }

  private static Matrix<N3, N1> stdDevs(PoseObservation observation, CameraConfig config) {
    double scale =
        observation.averageTagDistanceMeters()
            * observation.averageTagDistanceMeters()
            / observation.tagCount()
            * config.stdDevFactor();
    double linear = Math.max(0.05, 0.02 * scale);
    double angular =
        observation.type() == PoseObservationType.MULTI_TAG
            ? Math.max(0.1, 0.06 * scale)
            : Double.POSITIVE_INFINITY;
    return VecBuilder.fill(linear, linear, angular);
  }

  @Override
  public void close() {
    for (var item : io) item.close();
    for (var alert : healthAlerts) alert.close();
  }
}
