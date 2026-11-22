package frc.robot.subsystems.elevator;

import static edu.wpi.first.units.Units.Meters;
import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.config.RuntimeConfig.Mode;
import frc.robot.testing.FakeElevatorIO;
import frc.robot.testing.RobotTestBase;
import frc.robot.utils.ReferenceSource;
import org.junit.jupiter.api.Test;

class ElevatorTest extends RobotTestBase {
  @Test
  void unreferencedPositionControlIsRejected() {
    var io = new FakeElevatorIO();
    var elevator = track(new Elevator(io, Mode.SIM));
    enableTeleop();
    tick();
    assertFalse(elevator.requestGoal(Elevator.Goal.HIGH));
    tick();
    assertEquals(0, io.volts);
    assertEquals(ReferenceSource.UNREFERENCED, elevator.getReferenceSource());
  }

  @Test
  void timeoutDoesNotAssumeZeroAndStops() {
    var io = new FakeElevatorIO();
    var elevator = track(new Elevator(io, Mode.SIM));
    enableTeleop();
    tick();
    var home = elevator.homeCommand();
    scheduler.schedule(home);
    tick();
    assertEquals(ElevatorConstants.HOMING_VOLTS, io.volts);
    tick(160);
    assertFalse(scheduler.isScheduled(home));
    assertEquals(0, io.volts);
    assertEquals(ReferenceSource.UNREFERENCED, elevator.getReferenceSource());
    assertTrue(elevator.getFault().contains("timed out"));
  }

  @Test
  void conflictingStopCanAbortHoming() {
    var io = new FakeElevatorIO();
    var elevator = track(new Elevator(io, Mode.SIM));
    enableTeleop();
    tick();
    var home = elevator.homeCommand();
    scheduler.schedule(home);
    tick();
    scheduler.schedule(Commands.runOnce(elevator::stop, elevator));
    tick();
    assertFalse(scheduler.isScheduled(home));
    assertEquals(0, io.volts);
    assertEquals(ReferenceSource.UNREFERENCED, elevator.getReferenceSource());
  }

  @Test
  void verifiedHomeUsesTheMeasuredOffsetNotAnEncoderWrite() {
    var io = new FakeElevatorIO();
    io.position = 0.8;
    var elevator = track(new Elevator(io, Mode.SIM));
    enableTeleop();
    tick();
    elevator.requestHome();
    tick();
    io.homeSwitch = true;
    tick();
    assertEquals(ReferenceSource.VERIFIED_HOME, elevator.getReferenceSource());
    assertEquals(0, elevator.getHeight().in(Meters), 1e-9);
    assertEquals(0, io.volts);
    assertEquals(0.8, io.position);
  }

  @Test
  void manualAssumptionIsExplicitDisabledOnlyAndDistinguishable() {
    var io = new FakeElevatorIO();
    var elevator = track(new Elevator(io, Mode.SIM));
    tick();
    assertFalse(elevator.assumePosition(Meters.of(0), false));
    assertTrue(elevator.assumePosition(Meters.of(0), true));
    assertEquals(ReferenceSource.MANUAL_ASSUMPTION, elevator.getReferenceSource());
    enableTeleop();
    tick();
    assertFalse(elevator.assumePosition(Meters.of(0), true));
    assertTrue(elevator.requestGoal(Elevator.Goal.LOW));
  }

  @Test
  void invalidSensorInHomingCannotVerifyHome() {
    var io = new FakeElevatorIO();
    var elevator = track(new Elevator(io, Mode.SIM));
    enableTeleop();
    tick();
    elevator.requestHome();
    io.connected = false;
    io.homeSwitch = true;
    tick();
    assertEquals(ReferenceSource.UNREFERENCED, elevator.getReferenceSource());
    assertEquals(0, io.volts);
  }

  @Test
  void directionalGuardBlocksGravityAtUpperLimit() {
    var io = new FakeElevatorIO();
    io.position = ElevatorConstants.MAX_METERS;
    var elevator = track(new Elevator(io, Mode.SIM));
    tick();
    assertTrue(elevator.seedReconstructedPosition(Meters.of(ElevatorConstants.MAX_METERS)));
    enableTeleop();
    tick();
    assertTrue(elevator.hold());
    tick();
    assertEquals(0, io.volts);
    assertTrue(elevator.requestGoal(Elevator.Goal.LOW));
    tick(20);
    assertTrue(io.volts < 0);
  }

  @Test
  void disableDuringHomeAbortsWithoutReference() {
    var io = new FakeElevatorIO();
    var elevator = track(new Elevator(io, Mode.SIM));
    enableTeleop();
    tick();
    scheduler.schedule(elevator.homeCommand());
    tick();
    disable();
    tick();
    assertEquals(0, io.volts);
    assertEquals(ReferenceSource.UNREFERENCED, elevator.getReferenceSource());
  }

  @Test
  void invalidGoalStopsRatherThanHoldingOldGoal() {
    var io = new FakeElevatorIO();
    var elevator = track(new Elevator(io, Mode.SIM));
    tick();
    elevator.assumePosition(Meters.of(0), true);
    enableTeleop();
    tick();
    elevator.requestGoal(Elevator.Goal.LOW);
    tick(20);
    assertTrue(io.volts > 0);
    assertFalse(elevator.requestPosition(Meters.of(Double.NaN)));
    assertEquals(0, io.volts);
    assertFalse(elevator.requestPosition(Meters.of(2)));
    tick();
    assertEquals(0, io.volts);
  }

  @Test
  void controllerResetInvalidatesTheRelativeReferenceAndClearsDemand() {
    var io = new FakeElevatorIO();
    var elevator = track(new Elevator(io, Mode.SIM));
    tick();
    assertTrue(elevator.assumePosition(Meters.of(0), true));
    enableTeleop();
    tick();
    elevator.requestGoal(Elevator.Goal.LOW);
    tick(20);
    assertTrue(io.volts > 0);
    io.resetDetected = true;
    tick();
    assertEquals(0, io.volts);
    assertEquals(ReferenceSource.UNREFERENCED, elevator.getReferenceSource());
    io.resetDetected = false;
    tick();
    assertFalse(elevator.requestGoal(Elevator.Goal.LOW));
  }

  @Test
  void simulationHomesThenReachesAndHoldsGoal() {
    var elevator = track(new Elevator(new ElevatorIOSim(), Mode.SIM));
    enableTeleop();
    tick();
    scheduler.schedule(elevator.homeCommand());
    tick(3);
    assertEquals(ReferenceSource.VERIFIED_HOME, elevator.getReferenceSource());
    assertTrue(elevator.requestGoal(Elevator.Goal.HIGH));
    tick(250);
    assertTrue(elevator.atGoal(), "Height=" + elevator.getHeight());
    disable();
    tick();
    assertEquals(Elevator.ControlMode.STOPPED, elevator.getControlMode());
  }
}
