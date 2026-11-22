package frc.robot.config;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.subsystems.arm.ArmConstants;
import frc.robot.subsystems.elevator.ElevatorConstants;
import frc.robot.subsystems.roller.RollerConstants;
import frc.robot.testing.RobotTestBase;
import org.junit.jupiter.api.Test;

class ExecutionModeTest extends RobotTestBase {
  @Test
  void replayUsesRealGainsNotDesktopSimulationGains() {
    assertEquals(
        RollerConstants.kP(RuntimeConfig.Mode.REAL), RollerConstants.kP(RuntimeConfig.Mode.REPLAY));
    assertEquals(
        ElevatorConstants.kP(RuntimeConfig.Mode.REAL),
        ElevatorConstants.kP(RuntimeConfig.Mode.REPLAY));
    assertEquals(
        ArmConstants.kP(RuntimeConfig.Mode.REAL), ArmConstants.kP(RuntimeConfig.Mode.REPLAY));
    assertEquals(
        DriveConstants.driveKP(RuntimeConfig.Mode.REAL),
        DriveConstants.driveKP(RuntimeConfig.Mode.REPLAY));
    assertNotEquals(
        ArmConstants.kP(RuntimeConfig.Mode.SIM), ArmConstants.kP(RuntimeConfig.Mode.REPLAY));
  }

  @Test
  void noOpReplayIoDoesNotInventHealthySimulationInputs() {
    var drive = track(SubsystemFactory.drive(RuntimeConfig.Mode.REPLAY));
    var roller = track(SubsystemFactory.roller("Replay", 20, true, RuntimeConfig.Mode.REPLAY));
    var elevator = track(SubsystemFactory.elevator(RuntimeConfig.Mode.REPLAY));
    var arm = track(SubsystemFactory.arm(RuntimeConfig.Mode.REPLAY));
    enableTeleop();
    tick(10);
    assertFalse(drive.isHealthy());
    assertFalse(roller.isHealthy());
    assertFalse(elevator.isHealthy());
    assertFalse(arm.isHealthy());
  }
}
