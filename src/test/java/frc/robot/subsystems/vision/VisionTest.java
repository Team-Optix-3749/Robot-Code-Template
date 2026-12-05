package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.config.VisionConfig;
import frc.robot.config.VisionConfig.CameraConfig;
import frc.robot.subsystems.vision.VisionIO.PoseObservation;
import frc.robot.subsystems.vision.VisionIO.PoseObservationType;
import java.util.Comparator;
import java.util.UUID;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.simulation.SimHooks;

class VisionTest {
  private PoseObservation observation(
      double timestamp, double ambiguity, double distance, Pose3d pose) {
    return new PoseObservation(
        timestamp, pose, ambiguity, 1, distance, PoseObservationType.SINGLE_TAG);
  }

  @Test
  void acceptsPlausibleObservation() {
    assertTrue(
        Vision.rejectionReason(observation(10, 0.1, 2, new Pose3d(1, 1, 0, new Rotation3d())), 10.1)
            .isEmpty());
  }

  @Test
  void nonfiniteDataCannotPassComparisonChecks() {
    var pose = new Pose3d(1, 1, 0, new Rotation3d());
    assertTrue(Vision.rejectionReason(observation(Double.NaN, 0.1, 2, pose), 10).isPresent());
    assertTrue(Vision.rejectionReason(observation(10, Double.NaN, 2, pose), 10).isPresent());
    assertTrue(Vision.rejectionReason(observation(10, 0.1, Double.NaN, pose), 10).isPresent());
    assertTrue(
        Vision.rejectionReason(
                observation(10, 0.1, 2, new Pose3d(Double.NaN, 1, 0, new Rotation3d())), 10)
            .isPresent());
  }

  @Test
  void rejectsStaleFutureAmbiguousAndImpossibleObservations() {
    var pose = new Pose3d(1, 1, 0, new Rotation3d());
    assertTrue(Vision.rejectionReason(observation(8, 0.1, 2, pose), 10).isPresent());
    assertTrue(Vision.rejectionReason(observation(11, 0.1, 2, pose), 10).isPresent());
    assertTrue(Vision.rejectionReason(observation(10, 0.9, 2, pose), 10).isPresent());
    assertTrue(Vision.rejectionReason(observation(10, 0.1, 0, pose), 10).isPresent());
    assertTrue(
        Vision.rejectionReason(observation(10, 0.1, 2, new Pose3d(1, 1, 2, new Rotation3d())), 10)
            .isPresent());
    assertTrue(Vision.rejectionReason(null, 10).isPresent());
  }

  @Test
  void photonSimulationProducesTagObservationsOnDesktop() throws Exception {
    if (!HAL.initialize()) throw new IllegalStateException("HAL initialization failed");
    SimHooks.pauseTiming();
    var tag =
        VisionConfig.APRILTAG_FIELD.getTags().stream()
            .min(Comparator.comparingDouble(candidate -> candidate.getPose().getZ()))
            .orElseThrow();
    var tagPose = tag.getPose();
    var cameraPose = tagPose.plus(new Transform3d(2, 0, 0, Rotation3d.ZERO));
    var groundTruth =
        new Pose2d(
            cameraPose.getX(),
            cameraPose.getY(),
            new Rotation2d(cameraPose.getRotation().getZ() + Math.PI));
    var config = new CameraConfig("vision-sim-" + UUID.randomUUID(), Transform3d.ZERO, 1);
    var io = new PhotonVisionIOSim(config, () -> groundTruth);
    var inputs = new VisionInputsAutoLogged();
    try {
      var observed = false;
      for (int i = 0; i < 150 && !observed; i++) {
        SimHooks.stepTiming(0.01);
        io.updateInputs(inputs);
        var id = tag.getID();
        observed =
            java.util.Arrays.stream(inputs.visibleTagIds).anyMatch(value -> value == id)
                || java.util.Arrays.stream(inputs.poseObservations)
                    .map(PoseObservation::robotPose)
                    .anyMatch(
                        pose ->
                            pose.getTranslation().getDistance(cameraPose.getTranslation()) < 1.0);
        Thread.sleep(5);
      }
      assertTrue(
          observed,
          "No simulated tag observation; visibleTagIds="
              + java.util.Arrays.toString(inputs.visibleTagIds)
              + ", observations="
              + java.util.Arrays.toString(inputs.poseObservations));
    } finally {
      io.close();
      SimHooks.resumeTiming();
    }
  }
}
