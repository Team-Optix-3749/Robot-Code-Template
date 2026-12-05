package frc.robot.subsystems.vision;

import frc.robot.config.VisionConfig;
import frc.robot.config.VisionConfig.CameraConfig;
import java.util.function.Supplier;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

/** Independent camera world; ground truth must not be the vision-corrected pose estimator. */
public final class PhotonVisionIOSim extends PhotonVisionIO {
  private final VisionSystemSim world;
  private final PhotonCameraSim cameraSim;
  private final Supplier<Pose2d> groundTruth;

  public PhotonVisionIOSim(CameraConfig config, Supplier<Pose2d> groundTruth) {
    super(config);
    this.groundTruth = groundTruth;
    world = new VisionSystemSim("world-" + config.name());
    world.addAprilTags(VisionConfig.APRILTAG_FIELD);
    var properties = new SimCameraProperties();
    properties.setCalibration(960, 720, Rotation2d.fromDegrees(90));
    properties.setCalibError(0.25, 0.08);
    properties.setFPS(30);
    properties.setAvgLatencyMs(50);
    properties.setLatencyStdDevMs(15);
    cameraSim = new PhotonCameraSim(camera, properties, VisionConfig.APRILTAG_FIELD);
    world.addCamera(cameraSim, robotToCamera);
  }

  @Override
  public void updateInputs(VisionInputs inputs) {
    world.update(groundTruth.get());
    super.updateInputs(inputs);
  }

  @Override
  public void close() {
    cameraSim.close();
    super.close();
  }
}
