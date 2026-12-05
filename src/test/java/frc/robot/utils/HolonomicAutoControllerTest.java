package frc.robot.utils;

import static org.junit.jupiter.api.Assertions.*;

import choreo.trajectory.SwerveSample;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.*;
import org.wpilib.math.kinematics.ChassisVelocities;

class HolonomicAutoControllerTest {
  static SwerveSample sample(double x, double y, double heading, double vx, double vy) {
    return new SwerveSample(0, x, y, heading, vx, vy, 0, 0, 0, 0, new double[4], new double[4]);
  }

  @Test
  void addsFeedbackToFieldVelocityWithoutProfilingTheTrajectoryAgain() {
    var controller = new HolonomicAutoController();
    var atTarget =
        controller.calculate(
            new Pose2d(1, 2, Rotation2d.fromDegrees(90)), sample(1, 2, Math.PI / 2, 1, 0));
    assertEquals(0, atTarget.vx, 1e-8);
    assertEquals(-1, atTarget.vy, 1e-8);
    controller.reset();
    var correction = controller.calculate(new Pose2d(), sample(0.1, 0, 0, 0.5, 0));
    assertTrue(correction.vx > 0.6, "Current positional error must correct immediately");
  }

  @Test
  void headingUsesShortestContinuousAngle() {
    var controller = new HolonomicAutoController();
    var output =
        controller.calculate(
            new Pose2d(0, 0, Rotation2d.fromDegrees(179)),
            sample(0, 0, Math.toRadians(-179), 0, 0));
    assertTrue(output.omega > 0 && output.omega < 0.5);
  }

  @Test
  void clampsCombinedTranslationAndRejectsNonFinitePoseAndSample() {
    var controller = new HolonomicAutoController();
    var output = controller.calculate(new Pose2d(), sample(100, 100, 2, 100, 100));
    assertTrue(Math.hypot(output.vx, output.vy) <= 4.3 + 1e-9);
    assertTrue(Math.abs(output.omega) <= 11 + 1e-9);
    output = controller.calculate(new Pose2d(), sample(Double.NaN, 0, 0, 0, 0));
    assertEquals(0, output.vx);
    output =
        controller.calculate(new Pose2d(Double.NaN, 0, new Rotation2d()), sample(0, 0, 0, 0, 0));
    assertEquals(0, output.vx);
  }

  @Test
  void correctsTranslationAndHeadingDisturbanceInClosedLoop() {
    var controller = new HolonomicAutoController();
    var target = sample(1, 1, 0.4, 0, 0);
    var pose = new Pose2d();
    for (int i = 0; i < 200; i++) {
      ChassisVelocities robot = controller.calculate(pose, target);
      ChassisVelocities field = robot.toFieldRelative(pose.getRotation());
      pose =
          new Pose2d(
              pose.getX() + field.vx * 0.02,
              pose.getY() + field.vy * 0.02,
              pose.getRotation().plus(Rotation2d.fromRadians(field.omega * 0.02)));
    }
    assertEquals(1, pose.getX(), 0.025);
    assertEquals(1, pose.getY(), 0.025);
    assertEquals(0.4, pose.getRotation().getRadians(), 0.025);
  }
}
