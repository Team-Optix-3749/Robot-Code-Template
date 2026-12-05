package frc.robot.commands.drive;

import static org.junit.jupiter.api.Assertions.*;

import choreo.util.ChoreoAllianceFlipUtil;
import frc.robot.Robot;
import frc.robot.auto.LoggedPathfinder;
import frc.robot.auto.Navigation;
import frc.robot.config.RuntimeConfig.Mode;
import frc.robot.subsystems.drive.Drive;
import frc.robot.testing.FakePathfinder;
import frc.robot.testing.FakeRobot;
import frc.robot.testing.RobotTestBase;
import java.util.Set;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.Commands;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

class DriveToPoseTest extends RobotTestBase {
  private void simulatedDrive() {
    Robot.drive = track(new Drive(Mode.SIM));
    enableTeleop();
    tick();
    Robot.drive.resetPose(new Pose2d(1, 1, new Rotation2d()));
  }

  private void finish(DriveToPose command) {
    for (int i = 0; i < 800 && scheduler.isScheduled(command); i++) tick();
    assertFalse(scheduler.isScheduled(command));
    assertEquals(DriveToPose.Result.SUCCEEDED, command.result(), command.failure());
  }

  @Test
  void nativePathfindingNavigatesAlignsAndStopsWithoutMechanismRequirements() {
    simulatedDrive();
    var planner = new FakePathfinder();
    var navigation = new Navigation(planner);
    var target = new Pose2d(3, 1.7, Rotation2d.fromDegrees(90));
    var command = navigation.driveToPose(target);
    assertEquals(Set.of(Robot.drive), command.getRequirements());
    scheduler.schedule(command);
    finish(command);
    assertEquals(new org.wpilib.math.geometry.Translation2d(1, 1), planner.start);
    assertEquals(target.getTranslation(), planner.goal);
    assertTrue(target.getTranslation().getDistance(Robot.drive.getPose().getTranslation()) < 0.07);
    assertTrue(
        Math.abs(target.getRotation().minus(Robot.drive.getPose().getRotation()).getRadians())
            < 0.06);
    tick(10);
    assertTrue(
        Math.hypot(Robot.drive.getChassisSpeeds().vx, Robot.drive.getChassisSpeeds().vy) < 0.12);
  }

  @Test
  void nearbyTargetStillAlignsTranslationAndHeadingInsteadOfAcceptingNativeEarlyFinish() {
    simulatedDrive();
    var planner = new FakePathfinder();
    var command =
        new Navigation(planner).driveToPose(new Pose2d(1.2, 1, Rotation2d.fromDegrees(80)));
    scheduler.schedule(command);
    tick(2);
    assertTrue(scheduler.isScheduled(command));
    finish(command);
    assertEquals(0, planner.requests, "PathPlanner itself skips pathfinding within 0.5 m");
    assertEquals(1.2, Robot.drive.getPose().getX(), 0.07);
    assertEquals(80, Robot.drive.getPose().getRotation().getDegrees(), 4);
  }

  @Test
  void targetAndStartingPoseAreReadAtInitializationNotAtBindingCreation() {
    simulatedDrive();
    var planner = new FakePathfinder();
    var target = new AtomicReference<>(new Pose2d(2, 1, new Rotation2d()));
    var command = new Navigation(planner).driveToPose(target::get);
    Robot.drive.resetPose(new Pose2d(1.5, 1.5, new Rotation2d()));
    target.set(new Pose2d(3, 2, new Rotation2d()));
    scheduler.schedule(command);
    finish(command);
    assertEquals(new org.wpilib.math.geometry.Translation2d(1.5, 1.5), planner.start);
    assertEquals(new org.wpilib.math.geometry.Translation2d(3, 2), planner.goal);
  }

  @Test
  void absoluteTargetsAreNotFlippedOnRedButAllianceTargetsAreFlippedOnce() {
    track(new FakeRobot());
    enableAuto(AllianceStationID.RED_1);
    tick();
    var navigation = new Navigation(new FakePathfinder());
    var target = new Pose2d(1, 2, Rotation2d.fromDegrees(30));
    var absolute = navigation.driveToPose(target);
    scheduler.schedule(absolute);
    assertEquals(target, absolute.target());
    absolute.cancel();
    var relative = navigation.driveToAlliancePose(() -> target);
    scheduler.schedule(relative);
    assertEquals(ChoreoAllianceFlipUtil.flip(target), relative.target());
  }

  @Test
  void missingPathTimesOutIncludingPlannerWaitWithoutEnteringAlignment() {
    var fake = track(new FakeRobot());
    enableTeleop();
    tick();
    var planner = new FakePathfinder();
    planner.providePath = false;
    var command = new Navigation(planner).driveToPose(new Pose2d(2, 0, new Rotation2d()));
    scheduler.schedule(command);
    tick(520);
    assertEquals(DriveToPose.Result.FAILED, command.result());
    assertTrue(command.failure().contains("timed out"));
    assertEquals(0, fake.modules[0].driveVolts);
  }

  @Test
  void invalidTargetAndUnavailableFeedbackFailClosed() {
    var fake = track(new FakeRobot());
    enableTeleop();
    tick();
    var navigation = new Navigation(new FakePathfinder());
    var invalid = navigation.driveToPose(new Pose2d(Double.NaN, 0, new Rotation2d()));
    scheduler.schedule(invalid);
    tick();
    assertEquals(DriveToPose.Result.FAILED, invalid.result());
    var moving = navigation.driveToPose(new Pose2d(2, 0, new Rotation2d()));
    scheduler.schedule(moving);
    tick(5);
    fake.gyro.connected = false;
    tick(2);
    assertEquals(DriveToPose.Result.FAILED, moving.result());
    assertEquals(0, fake.modules[0].driveVolts);
  }

  @Test
  void interruptionAndDisableStopImmediately() {
    var fake = track(new FakeRobot());
    enableTeleop();
    tick();
    var command =
        new Navigation(new FakePathfinder()).driveToPose(new Pose2d(2, 0, new Rotation2d()));
    scheduler.schedule(command);
    tick(5);
    scheduler.schedule(Commands.runOnce(Robot.drive::stopModules, Robot.drive));
    assertEquals(DriveToPose.Result.INTERRUPTED, command.result());
    assertEquals(0, fake.modules[0].driveVolts);
    scheduler.schedule(command);
    tick(3);
    disable();
    tick();
    assertEquals(DriveToPose.Result.INTERRUPTED, command.result());
    assertEquals(0, fake.modules[0].driveVolts);
  }

  @Test
  void replayNeverConstructsOrRunsALivePlanner() {
    var planner =
        new LoggedPathfinder(
            Mode.REPLAY,
            () -> {
              throw new AssertionError("Replay must not even construct a live planner");
            });
    assertFalse(planner.isNewPathAvailable());
    planner.setStartPosition(new org.wpilib.math.geometry.Translation2d());
    planner.setGoalPosition(new org.wpilib.math.geometry.Translation2d(2, 0));
  }
}
