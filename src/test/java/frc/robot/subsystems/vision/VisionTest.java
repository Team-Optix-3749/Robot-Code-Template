package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import frc.robot.subsystems.vision.VisionIO.PoseObservation;
import frc.robot.subsystems.vision.VisionIO.PoseObservationType;
import org.junit.jupiter.api.Test;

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
}
