package frc.robot.commands.drive;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Robot;
import frc.robot.config.RuntimeConfig.Mode;
import frc.robot.config.SubsystemFactory;
import frc.robot.testing.FakeRobot;
import frc.robot.testing.RobotTestBase;
import java.util.ArrayList;
import org.junit.jupiter.api.Test;

class AlignToPoseTest extends RobotTestBase {
  @Test
  void activelyRecoversPositionAndHeadingThenStopsUsingMeasuredArrival() {
    Robot.drive = track(SubsystemFactory.drive(Mode.SIM));
    enableTeleop();
    tick();
    assertTrue(Robot.drive.resetPose(new Pose2d(2, 2, Rotation2d.fromDegrees(179))));
    var target = new Pose2d(2.55, 2.2, Rotation2d.fromDegrees(-170));
    var failures = new ArrayList<String>();
    var command = new AlignToPose(() -> target, failures::add);
    scheduler.schedule(command);
    tick(10);
    assertTrue(scheduler.isScheduled(command));
    assertTrue(Robot.drive.getChassisSpeeds().vxMetersPerSecond != 0);
    for (int i = 0; i < 250 && scheduler.isScheduled(command); i++) tick();
    assertEquals(AlignToPose.Result.SUCCEEDED, command.result(), failures.toString());
    assertTrue(target.getTranslation().getDistance(Robot.drive.getPose().getTranslation()) < 0.07);
    assertTrue(
        Math.abs(target.getRotation().minus(Robot.drive.getPose().getRotation()).getRadians())
            < 0.06);
    tick(10);
    assertTrue(
        Math.hypot(
                Robot.drive.getChassisSpeeds().vxMetersPerSecond,
                Robot.drive.getChassisSpeeds().vyMetersPerSecond)
            < 0.12);
  }

  @Test
  void stationaryUnreachablePoseTimesOutWithoutPretendingToArrive() {
    var fake = track(new FakeRobot());
    enableTeleop();
    tick();
    var failures = new ArrayList<String>();
    var command = new AlignToPose(() -> new Pose2d(0.5, 0, new Rotation2d()), failures::add);
    scheduler.schedule(command);
    tick(210);
    assertEquals(AlignToPose.Result.FAILED, command.result());
    assertTrue(failures.get(0).contains("timed out"));
    assertEquals(0, fake.modules[0].driveVolts);
    assertEquals(0, Robot.drive.getPose().getX(), "Recovery must not reset odometry");
  }

  @Test
  void rejectsNonFiniteAndExcessivelyDistantTargets() {
    track(new FakeRobot());
    enableTeleop();
    tick();
    var invalid = new AlignToPose(() -> new Pose2d(Double.NaN, 0, new Rotation2d()), reason -> {});
    scheduler.schedule(invalid);
    tick();
    assertEquals(AlignToPose.Result.FAILED, invalid.result());
    var distant = new AlignToPose(() -> new Pose2d(20, 0, new Rotation2d()), reason -> {});
    scheduler.schedule(distant);
    tick();
    assertEquals(AlignToPose.Result.FAILED, distant.result());
  }

  @Test
  void lostFeedbackDisableAndConflictingCommandsStopAlignment() {
    var fake = track(new FakeRobot());
    enableTeleop();
    tick();
    var command = new AlignToPose(() -> new Pose2d(0.5, 0, new Rotation2d()), reason -> {});
    scheduler.schedule(command);
    tick(10);
    fake.gyro.connected = false;
    tick();
    assertEquals(AlignToPose.Result.FAILED, command.result());
    assertEquals(0, fake.modules[0].driveVolts);
    fake.gyro.connected = true;
    tick();
    scheduler.schedule(command);
    tick(3);
    scheduler.schedule(Commands.runOnce(Robot.drive::stopModules, Robot.drive));
    assertEquals(AlignToPose.Result.INTERRUPTED, command.result());
    scheduler.schedule(command);
    tick(3);
    disable();
    tick();
    assertEquals(AlignToPose.Result.INTERRUPTED, command.result());
    assertEquals(0, fake.modules[0].driveVolts);
  }
}
