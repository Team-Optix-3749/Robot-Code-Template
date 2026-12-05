package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.linalg.VecBuilder;

class PoseEstimationTest {
  private static final double DT = 0.01;
  private static final double YAW = 0.0;

  private static SwerveDriveKinematics kinematics() {
    return new SwerveDriveKinematics(
        new org.wpilib.math.geometry.Translation2d(0.29, 0.29),
        new org.wpilib.math.geometry.Translation2d(0.29, -0.29),
        new org.wpilib.math.geometry.Translation2d(-0.29, 0.29),
        new org.wpilib.math.geometry.Translation2d(-0.29, -0.29));
  }

  private static void setRow(
      OdometrySampler.OdometryInputs batch,
      int row,
      double timestamp,
      double distance,
      double angle) {
    int offset = row * 10;
    batch.samples[offset] = timestamp;
    batch.samples[offset + 1] = YAW;
    for (int i = 0; i < 4; i++) {
      batch.samples[offset + 2 + i * 2] = distance;
      batch.samples[offset + 3 + i * 2] = angle;
    }
    batch.count = Math.max(batch.count, row + 1);
  }

  @Test
  void singleBatchIntegratesEachWheelPair() {
    var pose = new PoseEstimation(kinematics());
    var seed = new OdometrySampler.OdometryInputs();
    setRow(seed, 0, DT, 0, 0);
    assertEquals(1, pose.update(DT, true, seed));
    assertEquals(0, pose.getPose().getX(), 1e-9);
    assertEquals(0, pose.getPose().getY(), 1e-9);

    var batch = new OdometrySampler.OdometryInputs();
    setRow(batch, 0, 2 * DT, 1, 0);
    setRow(batch, 1, 3 * DT, 2, Math.PI / 2);
    batch.count = 2;
    assertEquals(2, pose.update(3 * DT, true, batch));
    assertEquals(1.0, pose.getPose().getX(), 1e-6);
    assertEquals(1.0, pose.getPose().getY(), 1e-6);
    assertEquals(0, pose.getPose().getRotation().getRadians(), 1e-9);
    assertTrue(pose.hasFreshOdometry(3 * DT));
  }

  @Test
  void invalidRowsDoNotMovePoseAndFreshnessExpires() {
    var pose = new PoseEstimation(kinematics());
    var seed = new OdometrySampler.OdometryInputs();
    setRow(seed, 0, DT, 0, 0);
    pose.update(DT, true, seed);
    Pose2d held = pose.getPose();

    var bad = new OdometrySampler.OdometryInputs();
    setRow(bad, 0, 2 * DT, 5, 0);
    bad.samples[0] = Double.NaN;
    setRow(bad, 1, 3 * DT, 5, 0);
    bad.samples[10 + 3] = Double.POSITIVE_INFINITY;
    setRow(bad, 2, DT, 5, 0); // duplicate baseline timestamp
    setRow(bad, 3, 4 * DT, 5, 0);
    bad.samples[30] = 1000; // future
    assertEquals(0, pose.update(3 * DT, true, bad));
    assertEquals(held, pose.getPose());
    assertFalse(pose.hasFreshOdometry(3 * DT + 0.101));

    var good = new OdometrySampler.OdometryInputs();
    setRow(good, 0, 3 * DT, 5, 0);
    assertEquals(1, pose.update(3 * DT, true, good));
    assertTrue(pose.hasFreshOdometry(3 * DT));
  }

  @Test
  void largeEncoderJumpRebaselinesWithoutMovingPose() {
    var pose = new PoseEstimation(kinematics());
    var seed = new OdometrySampler.OdometryInputs();
    setRow(seed, 0, DT, 0, 0);
    pose.update(DT, true, seed);
    Pose2d held = pose.getPose();

    var jump = new OdometrySampler.OdometryInputs();
    setRow(jump, 0, 2 * DT, 100, 0);
    assertEquals(1, pose.update(2 * DT, true, jump));
    assertEquals(held, pose.getPose());

    var delta = new OdometrySampler.OdometryInputs();
    setRow(delta, 0, 3 * DT, 100.25, 0);
    assertEquals(1, pose.update(3 * DT, true, delta));
    assertEquals(0.25, pose.getPose().getX(), 1e-6);
  }

  @Test
  void resetHoldsPoseUntilFreshBaselineAndRejectsOldVision() {
    var pose = new PoseEstimation(kinematics());
    var seed = new OdometrySampler.OdometryInputs();
    setRow(seed, 0, DT, 0, 0);
    pose.update(DT, true, seed);
    Pose2d resetPose = new Pose2d(2, 3, Rotation2d.fromRadians(0.5));
    pose.reset(resetPose, 2 * DT);
    assertEquals(resetPose, pose.getPose());

    var preReset = new OdometrySampler.OdometryInputs();
    setRow(preReset, 0, DT, 1, 0);
    assertEquals(0, pose.update(2 * DT, true, preReset));
    long rejectedBefore = pose.rejectedVision();
    pose.addVisionMeasurement(
        new Pose2d(9, 9, Rotation2d.fromRadians(0.5)),
        DT,
        VecBuilder.fill(0.1, 0.1, Double.POSITIVE_INFINITY));
    assertEquals(0, pose.update(2 * DT, true, preReset));
    assertEquals(resetPose, pose.getPose());

    var fresh = new OdometrySampler.OdometryInputs();
    setRow(fresh, 0, 3 * DT, 0.5, 0);
    assertEquals(1, pose.update(3 * DT, true, fresh));
    assertEquals(resetPose, pose.getPose());
    assertTrue(pose.rejectedVision() > rejectedBefore);

    var delta = new OdometrySampler.OdometryInputs();
    setRow(delta, 0, 4 * DT, 0.75, 0);
    assertEquals(1, pose.update(4 * DT, true, delta));
    assertEquals(resetPose.getX() + 0.25 * Math.cos(0.5), pose.getPose().getX(), 1e-6);
    assertEquals(resetPose.getY() + 0.25 * Math.sin(0.5), pose.getPose().getY(), 1e-6);
    assertEquals(
        resetPose.getRotation().getRadians(), pose.getPose().getRotation().getRadians(), 1e-9);
  }

  @Test
  void delayedVisionFusesTranslationWithoutChangingYaw() {
    var pose = new PoseEstimation(kinematics());
    var seed = new OdometrySampler.OdometryInputs();
    setRow(seed, 0, 1.0, 0, 0);
    pose.update(1.0, true, seed);
    var move = new OdometrySampler.OdometryInputs();
    setRow(move, 0, 1.01, 0.01, 0);
    pose.update(1.01, true, move);
    Pose2d before = pose.getPose();
    pose.addVisionMeasurement(
        new Pose2d(before.getX() + 0.2, before.getY(), before.getRotation()),
        1.005,
        VecBuilder.fill(0.01, 0.01, Double.POSITIVE_INFINITY));
    var after = new OdometrySampler.OdometryInputs();
    setRow(after, 0, 1.02, 0.02, 0);
    pose.update(1.02, true, after);
    assertEquals(
        before.getRotation().getRadians(), pose.getPose().getRotation().getRadians(), 1e-9);
    assertTrue(pose.getPose().getTranslation().getDistance(before.getTranslation()) > 0.05);
  }
}
