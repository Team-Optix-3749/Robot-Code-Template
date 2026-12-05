package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.Robot;
import frc.robot.testing.FakeRobot;
import frc.robot.testing.RobotTestBase;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

class DriveTest extends RobotTestBase {
  @Test
  void robotRelativeRequestAndDisableOutputGuard() {
    var fake = track(new FakeRobot());
    enableTeleop();
    tick();
    Robot.drive.driveRobotRelative(new ChassisVelocities(1, 0, 0));
    tick();
    assertTrue(fake.modules[0].driveVolts > 0);
    disable();
    tick();
    for (var module : fake.modules) {
      assertEquals(0, module.driveVolts);
      assertEquals(0, module.turnVolts);
    }
    enableTeleop();
    tick();
    assertEquals(0, fake.modules[0].driveVolts);
  }

  @Test
  void initiallyPerpendicularWheelsStillSteerTowardTheTarget() {
    var fake = track(new FakeRobot());
    enableTeleop();
    tick();
    Robot.drive.driveRobotRelative(new ChassisVelocities(0, 1, 0));
    tick();
    assertTrue(
        Math.abs(fake.modules[0].turnVolts) > 1, "Cosine scaling must not erase the steering goal");
  }

  @Test
  void invalidRequestAndMeasurementStopAllModules() {
    var fake = track(new FakeRobot());
    enableTeleop();
    tick();
    Robot.drive.driveRobotRelative(new ChassisVelocities(1, 0, 0));
    tick();
    assertFalse(Robot.drive.driveRobotRelative(new ChassisVelocities(Double.NaN, 0, 0)));
    assertEquals(0, fake.modules[0].driveVolts);
    Robot.drive.driveRobotRelative(new ChassisVelocities(1, 0, 0));
    fake.modules[1].position = Double.NaN;
    tick();
    assertFalse(Robot.drive.isHealthy());
    for (var module : fake.modules) assertEquals(0, module.driveVolts);
    assertTrue(Double.isFinite(Robot.drive.getPose().getX()));
  }

  @Test
  void staleCanOrUnconfiguredHardwareCannotDrive() {
    var fake = track(new FakeRobot());
    enableTeleop();
    tick();
    fake.modules[1].latency = 1;
    Robot.drive.driveRobotRelative(new ChassisVelocities(1, 0, 0));
    tick();
    assertEquals(0, fake.modules[0].driveVolts);
    fake.modules[1].latency = 0;
    fake.modules[2].configured = false;
    tick();
    assertFalse(Robot.drive.isHealthy());
  }

  @Test
  void fieldRelativeApiActuallyConvertsIntoRobotCoordinates() {
    var fake = track(new FakeRobot());
    enableTeleop();
    tick();
    assertTrue(Robot.drive.resetPose(new Pose2d(1, 1, Rotation2d.fromDegrees(90))));
    Robot.drive.driveFieldRelative(1, 0, 0);
    tick();
    assertTrue(fake.modules[0].turnVolts < 0, "Field +X at heading +90 needs robot -Y");
  }

  @Test
  void moduleResetOrHardwareFaultStopsEveryModule() {
    var fake = track(new FakeRobot());
    enableTeleop();
    tick();
    Robot.drive.driveRobotRelative(new ChassisVelocities(1, 0, 0));
    tick();
    fake.modules[2].resetDetected = true;
    tick();
    assertFalse(Robot.drive.isHealthy());
    for (var module : fake.modules) assertEquals(0, module.driveVolts);
    fake.modules[2].resetDetected = false;
    tick();
    assertEquals(0, fake.modules[0].driveVolts);
    fake.modules[1].hardwareFault = true;
    tick();
    assertFalse(Robot.drive.isHealthy());
  }

  @Test
  void brakeRequestReachesEveryIo() {
    var fake = track(new FakeRobot());
    assertTrue(Robot.drive.setBrakeMode(true));
    for (var module : fake.modules) assertTrue(module.brake);
  }
}
