package frc.robot.testing;

import frc.robot.Robot;
import frc.robot.config.RuntimeConfig.Mode;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.roller.Roller;

/** Explicit Robot.* installation, without constructing LoggedRobot or any vendor hardware. */
public final class FakeRobot implements AutoCloseable {
  public final FakeRollerIO roller = new FakeRollerIO(), feeder = new FakeRollerIO();
  public final FakeElevatorIO elevator = new FakeElevatorIO();
  public final FakeArmIO arm = new FakeArmIO();
  public final FakeGyroIO gyro = new FakeGyroIO();
  public final FakeModuleIO[] modules = {
    new FakeModuleIO(), new FakeModuleIO(), new FakeModuleIO(), new FakeModuleIO()
  };

  public FakeRobot() {
    Robot.drive = new Drive(gyro, Mode.SIM, modules);
    Robot.roller = new Roller("Example", roller, Mode.SIM);
    Robot.feeder = new Roller("Feeder", feeder, Mode.SIM);
    Robot.elevator = new Elevator(elevator, Mode.SIM);
    Robot.arm = new Arm(arm, Mode.SIM);
  }

  @Override
  public void close() {
    Robot.drive.close();
    Robot.roller.close();
    Robot.feeder.close();
    Robot.elevator.close();
    Robot.arm.close();
  }
}
