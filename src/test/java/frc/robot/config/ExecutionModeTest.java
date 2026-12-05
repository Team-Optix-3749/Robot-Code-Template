package frc.robot.config;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.ArmConstants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorConstants;
import frc.robot.subsystems.roller.Roller;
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
    var drive = track(new Drive(RuntimeConfig.Mode.REPLAY));
    var roller = track(new Roller("Replay", 20, true, RuntimeConfig.Mode.REPLAY));
    var elevator = track(new Elevator(RuntimeConfig.Mode.REPLAY));
    var arm = track(new Arm(RuntimeConfig.Mode.REPLAY));
    enableTeleop();
    tick(10);
    assertFalse(drive.isHealthy());
    assertFalse(roller.isHealthy());
    assertFalse(elevator.isHealthy());
    assertFalse(arm.isHealthy());
  }
}
