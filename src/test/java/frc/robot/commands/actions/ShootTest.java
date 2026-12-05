package frc.robot.commands.actions;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.Robot;
import frc.robot.commands.OperatorCommands;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.testing.FakeRobot;
import frc.robot.testing.RobotTestBase;
import java.util.ArrayList;
import org.junit.jupiter.api.Test;

class ShootTest extends RobotTestBase {
  private FakeRobot preparedRobot() {
    var fake = track(new FakeRobot());
    enableTeleop();
    tick();
    fake.elevator.homeSwitch = true;
    Robot.elevator.requestHome();
    tick();
    fake.elevator.homeSwitch = false;
    fake.elevator.position = Elevator.Goal.LOW.meters;
    fake.arm.position = Arm.Goal.HIGH.radians;
    tick();
    return fake;
  }

  @Test
  void ordinaryShotWaitsForMeasuredReadinessAndDwell() {
    var fake = preparedRobot();
    var shot = new Shoot();
    scheduler.schedule(shot);
    tick(20);
    assertEquals(0, fake.feeder.volts);
    fake.roller.velocity = 180;
    tick(3);
    assertEquals(0, fake.feeder.volts, "No instantaneous-ready feed");
    tick(10);
    assertTrue(fake.feeder.volts > 0);
  }

  @Test
  void readinessLossImmediatelyPausesNormalFeeding() {
    var fake = preparedRobot();
    fake.roller.velocity = 180;
    scheduler.schedule(new Shoot());
    tick(15);
    assertTrue(fake.feeder.volts > 0);
    fake.roller.velocity = 100;
    tick();
    assertEquals(0, fake.feeder.volts);
    fake.roller.velocity = 180;
    tick(3);
    assertEquals(0, fake.feeder.volts);
    tick(10);
    assertTrue(fake.feeder.volts > 0);
  }

  @Test
  void failedReadinessTimeoutNeverFeeds() {
    var fake = preparedRobot();
    var failures = new ArrayList<String>();
    var shot = new Shoot(1, failures::add);
    scheduler.schedule(shot);
    tick(220);
    assertFalse(scheduler.isScheduled(shot));
    assertEquals(1, failures.size());
    assertEquals(0, fake.feeder.volts);
    assertEquals(0, fake.roller.volts);
  }

  @Test
  void forceFeedBypassesShotReadinessButNotFeedbackSafety() {
    var fake = preparedRobot();
    var force = OperatorCommands.forceFeed();
    scheduler.schedule(force);
    tick(3);
    assertTrue(fake.feeder.volts > 0);
    fake.feeder.connected = false;
    tick();
    assertEquals(0, fake.feeder.volts);
  }

  @Test
  void forceFeedInterruptsOrdinaryShotAndCleansUpItsActuators() {
    var fake = preparedRobot();
    var shot = new Shoot();
    scheduler.schedule(shot);
    tick(10);
    var force = OperatorCommands.forceFeed();
    scheduler.schedule(force);
    tick(2);
    assertFalse(scheduler.isScheduled(shot));
    assertTrue(fake.feeder.volts > 0);
    assertEquals(0, fake.roller.volts);
    scheduler.cancel(force);
    assertEquals(0, fake.feeder.volts);
  }

  @Test
  void unknownReferencePreventsShooting() {
    var fake = track(new FakeRobot());
    enableTeleop();
    tick();
    var shot = new Shoot();
    scheduler.schedule(shot);
    tick(10);
    assertFalse(scheduler.isScheduled(shot));
    assertEquals(0, fake.feeder.volts);
    assertEquals(0, fake.roller.volts);
  }

  @Test
  void cancellationAndDisableStopEveryOwnedActuator() {
    var fake = preparedRobot();
    fake.roller.velocity = 180;
    var shot = new Shoot();
    scheduler.schedule(shot);
    tick(15);
    scheduler.cancel(shot);
    assertEquals(0, fake.feeder.volts);
    assertEquals(0, fake.roller.volts);
    assertEquals(0, fake.elevator.volts);
    assertEquals(0, fake.arm.volts);
    scheduler.schedule(new Shoot());
    tick(15);
    disable();
    tick();
    assertEquals(0, fake.feeder.volts);
  }
}
