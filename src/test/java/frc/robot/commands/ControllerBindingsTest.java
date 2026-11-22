package frc.robot.commands;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import frc.robot.Robot;
import frc.robot.config.ButtonBindings;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.testing.FakeRobot;
import frc.robot.testing.RobotTestBase;
import org.junit.jupiter.api.Test;

class ControllerBindingsTest extends RobotTestBase {
  private FakeRobot boundRobot() {
    var fake = track(new FakeRobot());
    DriverStationSim.setJoystickAxisCount(0, 6);
    DriverStationSim.setJoystickButtonCount(0, 10);
    DriverStationSim.setJoystickIsXbox(0, true);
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
    DriverStationSim.setJoystickAxis(0, 3, 1);
    tick(10);
    assertEquals(0, fake.feeder.volts, "Ordinary shot cannot feed an unreferenced elevator");
    DriverStationSim.setJoystickButton(0, 2, true);
    tick(3);
    assertTrue(fake.feeder.volts > 0);
    DriverStationSim.setJoystickButton(0, 2, false);
    tick();
    assertEquals(0, fake.feeder.volts);
  }

  @Test
  void mechanismBindingsDoNotOverrideAutonomousActions() {
    var fake = boundRobot();
    enableAuto(edu.wpi.first.hal.AllianceStationID.Blue1);
    DriverStationSim.setJoystickButton(0, 2, true);
    DriverStationSim.setJoystickButton(0, 5, true);
    tick(5);
    assertEquals(0, fake.feeder.volts);
    assertEquals(Elevator.ControlMode.STOPPED, Robot.elevator.getControlMode());
  }

  @Test
  void xCanInterruptTheActualBoundHomeCommand() {
    var fake = boundRobot();
    DriverStationSim.setJoystickButton(0, 5, true);
    tick(3);
    assertEquals(Elevator.ControlMode.HOMING, Robot.elevator.getControlMode());
    assertTrue(fake.elevator.volts < 0);
    DriverStationSim.setJoystickButton(0, 3, true);
    tick(2);
    assertEquals(Elevator.ControlMode.STOPPED, Robot.elevator.getControlMode());
    assertEquals(0, fake.elevator.volts);
  }
}
