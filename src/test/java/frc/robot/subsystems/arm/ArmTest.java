package frc.robot.subsystems.arm;

import static edu.wpi.first.units.Units.Radians;
import static org.junit.jupiter.api.Assertions.*;

import frc.robot.config.RuntimeConfig.Mode;
import frc.robot.testing.FakeArmIO;
import frc.robot.testing.RobotTestBase;
import frc.robot.utils.ReferenceSource;
import org.junit.jupiter.api.Test;

class ArmTest extends RobotTestBase {
  @Test
  void absoluteReferenceAndMeasuredGoalAreSeparateFromControlMode() {
    var io = new FakeArmIO();
    var arm = track(new Arm(io, Mode.SIM));
    enableTeleop();
    tick();
    assertEquals(ReferenceSource.ABSOLUTE_SENSOR, arm.getReferenceSource());
    assertFalse(arm.atGoal());
    arm.requestGoal(Arm.Goal.HIGH);
    io.position = Arm.Goal.HIGH.radians;
    tick();
    assertTrue(arm.atGoal());
    io.velocity = 1;
    tick();
    assertFalse(arm.atGoal());
    arm.stop();
    assertEquals(0, io.volts);
  }

  @Test
  void invalidAbsoluteInputStopsAndRequiresANewRequestAfterRecovery() {
    var io = new FakeArmIO();
    var arm = track(new Arm(io, Mode.SIM));
    enableTeleop();
    tick();
    arm.requestGoal(Arm.Goal.HIGH);
    tick(20);
    assertTrue(io.volts > 0);
    io.absoluteValid = false;
    tick();
    assertEquals(0, io.volts);
    assertEquals(ReferenceSource.UNREFERENCED, arm.getReferenceSource());
    io.absoluteValid = true;
    tick();
    assertEquals(0, io.volts);
    io.position = Double.NaN;
    tick();
    assertEquals(0, io.volts);
    assertFalse(arm.requestGoal(Arm.Goal.HIGH));
  }

  @Test
  void invalidGoalFailsClosed() {
    var io = new FakeArmIO();
    var arm = track(new Arm(io, Mode.SIM));
    enableTeleop();
    tick();
    arm.requestGoal(Arm.Goal.HIGH);
    tick(20);
    assertFalse(arm.requestPosition(Radians.of(10)));
    assertEquals(0, io.volts);
    assertFalse(arm.requestPosition(Radians.of(Double.NaN)));
    tick();
    assertEquals(0, io.volts);
  }

  @Test
  void upperLimitBlocksPositiveGravityCompensationButAllowsRecovery() {
    var io = new FakeArmIO();
    io.position = ArmConstants.MAX_RAD;
    var arm = track(new Arm(io, Mode.SIM));
    enableTeleop();
    tick();
    arm.hold();
    tick();
    assertEquals(0, io.volts);
    arm.requestGoal(Arm.Goal.STOW);
    tick(30);
    assertTrue(io.volts < 0);
  }

  @Test
  void interruptionAndDisableStopOutput() {
    var io = new FakeArmIO();
    var arm = track(new Arm(io, Mode.SIM));
    enableTeleop();
    tick();
    var command = arm.goalCommand(Arm.Goal.HIGH);
    scheduler.schedule(command);
    tick(20);
    scheduler.cancel(command);
    assertEquals(0, io.volts);
    scheduler.schedule(command);
    tick(20);
    disable();
    tick();
    assertEquals(0, io.volts);
  }

  @Test
  void reportedHardwareSensorFaultInvalidatesReference() {
    var io = new FakeArmIO();
    var arm = track(new Arm(io, Mode.SIM));
    enableTeleop();
    tick();
    arm.requestGoal(Arm.Goal.HIGH);
    tick(20);
    io.hardwareFault = true;
    tick();
    assertEquals(0, io.volts);
    assertEquals(ReferenceSource.UNREFERENCED, arm.getReferenceSource());
    io.hardwareFault = false;
    tick();
    assertEquals(0, io.volts);
  }

  @Test
  void simulationReachesGoalWithGravityEnabled() {
    var arm = track(new Arm(new ArmIOSim(), Mode.SIM));
    enableTeleop();
    tick();
    arm.requestGoal(Arm.Goal.HIGH);
    tick(250);
    assertTrue(arm.atGoal(), "Angle=" + arm.getAngle());
  }
}
