package frc.robot.commands;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.Robot;
import frc.robot.config.ButtonBindings;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.testing.FakeRobot;
import frc.robot.testing.RobotTestBase;
import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.XboxController;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.simulation.DriverStationSim;

class ControllerBindingsTest extends RobotTestBase {
  private FakeRobot boundRobot() {
    var fake = track(new FakeRobot());
    DriverStationSim.setJoystickAxesMaximumIndex(0, 6);
    DriverStationSim.setJoystickButtonsMaximumIndex(0, XboxController.Button.DPAD_RIGHT.value + 1);
    DriverStationSim.setJoystickIsGamepad(0, true);
    DriverStationSim.setJoystickName(0, "Test Xbox");
    DriverStationSim.notifyNewData();
    new ButtonBindings();
    enableTeleop();
    tick(2);
    return fake;
  }

  @Test
  void bIsAnActualIndependentForceFeedBinding() {
    var fake = boundRobot();
    DriverStationSim.setJoystickAxis(0, XboxController.Axis.RIGHT_TRIGGER.value, 1);
    tick(10);
    assertEquals(0, fake.feeder.volts, "Ordinary shot cannot feed an unreferenced elevator");
    DriverStationSim.setJoystickButton(0, XboxController.Button.B.value, true);
    tick(3);
    assertTrue(fake.feeder.volts > 0);
    DriverStationSim.setJoystickButton(0, XboxController.Button.B.value, false);
    tick();
    assertEquals(0, fake.feeder.volts);
  }

  @Test
  void mechanismBindingsDoNotOverrideAutonomousActions() {
    var fake = boundRobot();
    enableAuto(AllianceStationID.BLUE_1);
    DriverStationSim.setJoystickButton(0, XboxController.Button.B.value, true);
    DriverStationSim.setJoystickButton(0, XboxController.Button.LEFT_BUMPER.value, true);
    tick(5);
    assertEquals(0, fake.feeder.volts);
    assertEquals(Elevator.ControlMode.STOPPED, Robot.elevator.getControlMode());
  }

  @Test
  void xCanInterruptTheActualBoundHomeCommand() {
    var fake = boundRobot();
    DriverStationSim.setJoystickButton(0, XboxController.Button.LEFT_BUMPER.value, true);
    tick(3);
    assertEquals(Elevator.ControlMode.HOMING, Robot.elevator.getControlMode());
    assertTrue(fake.elevator.volts < 0);
    DriverStationSim.setJoystickButton(0, XboxController.Button.X.value, true);
    tick(2);
    assertEquals(Elevator.ControlMode.STOPPED, Robot.elevator.getControlMode());
    assertEquals(0, fake.elevator.volts);
  }

  @Test
  void stowMovesBothMechanismsAndReleaseOrStopEndsThem() {
    var fake = boundRobot();
    fake.elevator.homeSwitch = true;
    Robot.elevator.requestHome();
    tick();
    fake.elevator.homeSwitch = false;
    fake.elevator.position = 0.20;
    fake.arm.position = 0.55;
    tick();
    DriverStationSim.setJoystickButton(0, XboxController.Button.A.value, true);
    tick(20);
    assertEquals(Elevator.ControlMode.POSITION, Robot.elevator.getControlMode());
    assertEquals(Arm.ControlMode.POSITION, Robot.arm.getControlMode());
    assertTrue(fake.elevator.volts < 0);
    assertTrue(fake.arm.volts < 0);
    fake.elevator.position = Elevator.Goal.STOW.meters;
    fake.arm.position = Arm.Goal.STOW.radians;
    tick(3);
    assertTrue(Robot.elevator.atGoal());
    assertTrue(Robot.arm.atGoal());
    DriverStationSim.setJoystickButton(0, XboxController.Button.A.value, false);
    tick(2);
    assertEquals(0, fake.elevator.volts);
    assertEquals(0, fake.arm.volts);
    fake.elevator.position = 0.20;
    fake.arm.position = 0.55;
    DriverStationSim.setJoystickButton(0, XboxController.Button.A.value, true);
    tick(20);
    assertTrue(fake.elevator.volts < 0);
    DriverStationSim.setJoystickButton(0, XboxController.Button.X.value, true);
    tick(3);
    assertEquals(0, fake.elevator.volts);
    assertEquals(0, fake.arm.volts);
    assertEquals(Elevator.ControlMode.STOPPED, Robot.elevator.getControlMode());
    assertEquals(Arm.ControlMode.STOPPED, Robot.arm.getControlMode());
    DriverStationSim.setJoystickButton(0, XboxController.Button.X.value, false);
    tick(5);
    assertEquals(0, fake.elevator.volts);
    assertEquals(0, fake.arm.volts);
  }
}
