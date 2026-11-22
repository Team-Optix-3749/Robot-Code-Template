package frc.robot.config;

import edu.wpi.first.math.geometry.Pose2d;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.ArmIO;
import frc.robot.subsystems.arm.ArmIOSim;
import frc.robot.subsystems.arm.ArmIOSpark;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon;
import frc.robot.subsystems.drive.GyroIOSim;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.ModuleIOSpark;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorIO;
import frc.robot.subsystems.elevator.ElevatorIOSim;
import frc.robot.subsystems.elevator.ElevatorIOSpark;
import frc.robot.subsystems.roller.Roller;
import frc.robot.subsystems.roller.RollerIO;
import frc.robot.subsystems.roller.RollerIOSim;
import frc.robot.subsystems.roller.RollerIOSpark;
import frc.robot.subsystems.vision.PhotonVisionIO;
import frc.robot.subsystems.vision.PhotonVisionIOSim;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionIO;
import java.util.function.Supplier;

/** The only place selecting REAL/SIM/REPLAY IO. No vendor devices or simulations in replay. */
public final class SubsystemFactory {
  private SubsystemFactory() {}

  public static Drive drive(RuntimeConfig.Mode mode) {
    var modules = new ModuleIO[4];
    for (int i = 0; i < 4; i++)
      modules[i] =
          switch (mode) {
            case REAL -> RobotHardware.DRIVE_ENABLED ? new ModuleIOSpark(i) : new ModuleIO() {};
            case SIM -> new ModuleIOSim();
            case REPLAY -> new ModuleIO() {};
          };
    GyroIO gyro =
        switch (mode) {
          case REAL ->
              RobotHardware.DRIVE_ENABLED
                  ? new GyroIOPigeon(RobotHardware.PIGEON_ID)
                  : new GyroIO() {};
          case SIM -> new GyroIOSim();
          case REPLAY -> new GyroIO() {};
        };
    return new Drive(gyro, mode, modules);
  }

  public static Roller roller(String name, int canId, boolean enabled, RuntimeConfig.Mode mode) {
    RollerIO io =
        switch (mode) {
          case REAL -> enabled ? new RollerIOSpark(canId) : new RollerIO() {};
          case SIM -> new RollerIOSim();
          case REPLAY -> new RollerIO() {};
        };
    return new Roller(name, io, mode);
  }

  public static Elevator elevator(RuntimeConfig.Mode mode) {
    ElevatorIO io =
        switch (mode) {
          case REAL ->
              RobotHardware.ELEVATOR_ENABLED
                  ? new ElevatorIOSpark(
                      RobotHardware.ELEVATOR_ID, RobotHardware.ELEVATOR_REFERENCE_DIO)
                  : new ElevatorIO() {};
          case SIM -> new ElevatorIOSim();
          case REPLAY -> new ElevatorIO() {};
        };
    return new Elevator(io, mode);
  }

  public static Arm arm(RuntimeConfig.Mode mode) {
    ArmIO io =
        switch (mode) {
          case REAL ->
              RobotHardware.ARM_ENABLED ? new ArmIOSpark(RobotHardware.ARM_ID) : new ArmIO() {};
          case SIM -> new ArmIOSim();
          case REPLAY -> new ArmIO() {};
        };
    return new Arm(io, mode);
  }

  public static Vision vision(
      RuntimeConfig.Mode mode, Vision.VisionConsumer consumer, Supplier<Pose2d> groundTruth) {
    VisionIO[] io = new VisionIO[VisionConfig.ENABLED_CAMERAS.length];
    for (int i = 0; i < io.length; i++)
      io[i] =
          switch (mode) {
            case REAL -> new PhotonVisionIO(VisionConfig.ENABLED_CAMERAS[i]);
            case SIM -> new PhotonVisionIOSim(VisionConfig.ENABLED_CAMERAS[i], groundTruth);
            case REPLAY -> new VisionIO() {};
          };
    return new Vision(consumer, VisionConfig.ENABLED_CAMERAS, io);
  }
}
