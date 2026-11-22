package frc.robot.subsystems.vision;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringSubscriber;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.config.VisionConfig;
import frc.robot.config.VisionConfig.CameraConfig;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.photonvision.PhotonCamera;
import org.photonvision.targeting.MultiTargetPNPResult;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

public class PhotonVisionIO implements VisionIO {
  protected final PhotonCamera camera;
  protected final Transform3d robotToCamera;
  private final StringSubscriber coprocessorVersion;

  private double lastResultReceivedSeconds = Double.NEGATIVE_INFINITY;

  public PhotonVisionIO(CameraConfig config) {
    this.camera = new PhotonCamera(config.name());
    this.robotToCamera = config.robotToCamera();
    this.coprocessorVersion =
        NetworkTableInstance.getDefault()
            .getTable(PhotonCamera.kTableName)
            .getStringTopic("version")
            .subscribe("");
  }

  @Override
  public void updateInputs(VisionInputs data) {
    double now = Timer.getFPGATimestamp();
    data.connected = camera.isConnected();
    data.coprocessorVersion = coprocessorVersion.get();

    List<PhotonPipelineResult> results = new ArrayList<>(camera.getAllUnreadResults());
    results.removeIf(result -> result == null);
    data.unreadResultCount = results.size();
    List<PoseObservation> observations = new ArrayList<>();

    for (PhotonPipelineResult result : results) {
      double timestamp = sanitizeTimestamp(result, now, data);
      Optional<PoseObservation> observation =
          result.getMultiTagResult().isPresent()
              ? getMultiTagObservation(result, result.getMultiTagResult().get(), timestamp)
              : getSingleTagObservation(result, timestamp);

      observation.ifPresent(observations::add);
    }

    if (!results.isEmpty()) {
      lastResultReceivedSeconds = now;
    }
    data.secondsSinceLastResult = now - lastResultReceivedSeconds;

    if (!data.connected) {
      data.visibleTagIds = new int[0];
    } else if (!results.isEmpty()) {
      data.latestResultTimestampSeconds = results.get(results.size() - 1).getTimestampSeconds();
      data.visibleTagIds =
          results.get(results.size() - 1).getTargets().stream()
              .mapToInt(PhotonTrackedTarget::getFiducialId)
              .sorted()
              .toArray();
    }
    data.poseObservations = observations.toArray(PoseObservation[]::new);
  }

  private double sanitizeTimestamp(PhotonPipelineResult result, double now, VisionInputs data) {
    double reported = result.getTimestampSeconds();
    double latency =
        MathUtil.clamp(
            result.metadata.getLatencyMillis() / 1000.0,
            0.0,
            VisionConfig.Health.MAX_PLAUSIBLE_LATENCY_SECONDS);
    double fallback = now - latency;
    double skew = reported - fallback;

    boolean useFallback =
        !Double.isFinite(skew)
            || Math.abs(skew) > VisionConfig.Health.TIMESTAMP_SKEW_TOLERANCE_SECONDS;

    data.lastTimestampSkewSeconds = Double.isFinite(skew) ? skew : Double.NaN;
    data.timestampFallbackActive = useFallback;

    return Math.min(useFallback ? fallback : reported, now);
  }

  private Optional<PoseObservation> getMultiTagObservation(
      PhotonPipelineResult result, MultiTargetPNPResult multiTag, double timestamp) {
    if (result.getTargets().isEmpty() || multiTag.fiducialIDsUsed.isEmpty())
      return Optional.empty();
    Transform3d fieldToCamera = multiTag.estimatedPose.best;
    Pose3d robotPose = toRobotPose(fieldToCamera);

    double totalDistance = 0;
    for (PhotonTrackedTarget target : result.getTargets()) {
      totalDistance += target.getBestCameraToTarget().getTranslation().getNorm();
    }

    return Optional.of(
        new PoseObservation(
            timestamp,
            robotPose,
            multiTag.estimatedPose.ambiguity,
            multiTag.fiducialIDsUsed.size(),
            totalDistance / result.getTargets().size(),
            PoseObservationType.MULTI_TAG));
  }

  private Optional<PoseObservation> getSingleTagObservation(
      PhotonPipelineResult result, double timestamp) {
    PhotonTrackedTarget best = null;
    Pose3d bestTagPose = null;

    for (PhotonTrackedTarget target : result.getTargets()) {
      Optional<Pose3d> tagPose = VisionConfig.APRILTAG_FIELD.getTagPose(target.getFiducialId());
      if (tagPose.isEmpty() || target.getPoseAmbiguity() < 0) {
        continue;
      }
      if (best == null || target.getPoseAmbiguity() < best.getPoseAmbiguity()) {
        best = target;
        bestTagPose = tagPose.get();
      }
    }

    if (best == null) {
      return Optional.empty();
    }

    Transform3d fieldToTag =
        new Transform3d(bestTagPose.getTranslation(), bestTagPose.getRotation());
    Transform3d cameraToTag = best.getBestCameraToTarget();
    Pose3d robotPose = toRobotPose(fieldToTag.plus(cameraToTag.inverse()));

    return Optional.of(
        new PoseObservation(
            timestamp,
            robotPose,
            best.getPoseAmbiguity(),
            1,
            cameraToTag.getTranslation().getNorm(),
            PoseObservationType.SINGLE_TAG));
  }

  @Override
  public void close() {
    camera.close();
    coprocessorVersion.close();
  }

  private Pose3d toRobotPose(Transform3d fieldToCamera) {
    Transform3d fieldToRobot = fieldToCamera.plus(robotToCamera.inverse());
    return new Pose3d(fieldToRobot.getTranslation(), fieldToRobot.getRotation());
  }
}
