package frc.robot.subsystems.roller;

import static edu.wpi.first.units.Units.*;
import static org.junit.jupiter.api.Assertions.*;

import frc.robot.config.RuntimeConfig.Mode;
import frc.robot.testing.FakeRollerIO;
import frc.robot.testing.RobotTestBase;
import org.junit.jupiter.api.Test;

class RollerTest extends RobotTestBase {
  @Test
  void fakeInputsAndGuardedOutputs() {
    var io = new FakeRollerIO();
    var roller = track(new Roller("Test", io, Mode.SIM));
    enableTeleop();
    tick();
    assertTrue(roller.requestVelocity(RadiansPerSecond.of(180)));
    tick();
    assertTrue(io.volts > 0);
    assertTrue(io.volts <= RollerConstants.MAX_VOLTS);
    assertFalse(roller.atGoal());
    io.velocity = 180;
    tick();
    assertTrue(roller.atGoal());
    io.connected = false;
    tick();
    assertEquals(0, io.volts);
    assertFalse(roller.atGoal());
    io.connected = true;
    tick();
    assertEquals(0, io.volts, "Recovery does not restore a stale demand");
  }

  @Test
  void nonfiniteAndOutOfRangeRequestsFailClosed() {
    var io = new FakeRollerIO();
    var roller = track(new Roller("Test", io, Mode.SIM));
    enableTeleop();
    tick();
    roller.requestVoltage(Volts.of(2));
    tick();
    assertEquals(2, io.volts);
    assertFalse(roller.requestVelocity(RadiansPerSecond.of(Double.NaN)));
    assertEquals(0, io.volts);
    assertFalse(roller.requestVelocity(RadiansPerSecond.of(1000)));
    tick();
    assertEquals(0, io.volts);
    assertFalse(roller.requestVoltage(Volts.of(Double.POSITIVE_INFINITY)));
    assertEquals(0, io.volts);
  }

  @Test
  void invalidMeasurementAndUnconfiguredHardwareStop() {
    var io = new FakeRollerIO();
    var roller = track(new Roller("Test", io, Mode.SIM));
    enableTeleop();
    tick();
    roller.requestVoltage(Volts.of(2));
    io.velocity = Double.NaN;
    tick();
    assertEquals(0, io.volts);
    io.velocity = 0;
    io.configured = false;
    roller.requestVoltage(Volts.of(2));
    tick();
    assertEquals(0, io.volts);
  }

  @Test
  void cancelAndDisableRemovePowerWithoutAutomaticResume() {
    var io = new FakeRollerIO();
    var roller = track(new Roller("Test", io, Mode.SIM));
    enableTeleop();
    tick();
    var command = roller.velocityCommand(RadiansPerSecond.of(180));
    scheduler.schedule(command);
    tick(2);
    assertTrue(io.volts > 0);
    scheduler.cancel(command);
    assertEquals(0, io.volts);
    scheduler.schedule(command);
    tick(2);
    disable();
    tick();
    assertEquals(0, io.volts);
    enableTeleop();
    tick();
    assertEquals(0, io.volts);
  }

  @Test
  void hardwareFaultOrResetCannotRetainAVoltageRequest() {
    var io = new FakeRollerIO();
    var roller = track(new Roller("Test", io, Mode.SIM));
    enableTeleop();
    tick();
    roller.requestVoltage(Volts.of(3));
    tick();
    assertEquals(3, io.volts);
    io.hardwareFault = true;
    tick();
    assertEquals(0, io.volts);
    io.hardwareFault = false;
    tick();
    assertEquals(0, io.volts);
    roller.requestVoltage(Volts.of(3));
    io.resetDetected = true;
    tick();
    assertEquals(0, io.volts);
  }

  @Test
  void closedLoopSimulationReachesRequestedVelocity() {
    var roller = track(new Roller("SimTest", new RollerIOSim(), Mode.SIM));
    enableTeleop();
    tick();
    roller.requestVelocity(RadiansPerSecond.of(180));
    tick(150);
    assertTrue(roller.atGoal(), "Measured speed=" + roller.getVelocity());
    roller.stop();
    assertFalse(roller.atGoal());
  }
}
