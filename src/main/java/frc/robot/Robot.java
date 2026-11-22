package frc.robot;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.robot.auto.AutoChooser;
import frc.robot.auto.Autos;
import frc.robot.auto.Navigation;
import frc.robot.config.ButtonBindings;
import frc.robot.config.RobotHardware;
import frc.robot.config.RuntimeConfig;
import frc.robot.config.SubsystemFactory;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.roller.Roller;
import frc.robot.subsystems.vision.Vision;
import frc.robot.telemetry.Telemetry;
import frc.robot.utils.LoggedTracer;
import java.util.Set;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;

/** Explicit startup order, with the team's Robot.* access convention preserved in commands. */
public final class Robot extends LoggedRobot {
  public static Drive drive;
  public static Roller roller;
  public static Roller feeder;
  public static Elevator elevator;
  public static Arm arm;
  public static Vision vision;
  public static Navigation navigation;
  private final RuntimeConfig.Mode mode;
  private AutoChooser autos;
  private ButtonBindings bindings;

  public Robot() {
    mode = RuntimeConfig.mode();
    Telemetry.start(this, mode);
  }

  @Override
  public void robotInit() {
    // Phase 1: assign every global. No commands/defaults/bindings in subsystem constructors.
    drive = SubsystemFactory.drive(mode);
    roller =
        SubsystemFactory.roller(
            "Example", RobotHardware.ROLLER_ID, RobotHardware.ROLLER_ENABLED, mode);
    feeder =
        SubsystemFactory.roller(
            "Feeder", RobotHardware.FEEDER_ID, RobotHardware.FEEDER_ENABLED, mode);
    elevator = SubsystemFactory.elevator(mode);
    arm = SubsystemFactory.arm(mode);
    vision =
        SubsystemFactory.vision(mode, drive::addVisionMeasurement, drive::getSimulationGroundTruth);
    // Phase 2: commands and coordinated policies may safely access all Robot.* globals.
    navigation = new Navigation(mode);
    bindings = new ButtonBindings();
    autos = new AutoChooser();
    if (mode != RuntimeConfig.Mode.REAL)
      autos.register(
          "Example straight (SIM ONLY)",
          Autos::exampleStraight,
          AutoChooser.Qualification.SIM_TESTED);
    if (mode != RuntimeConfig.Mode.REAL) DriverStation.silenceJoystickConnectionWarning(true);
  }

  @Override
  public void robotPeriodic() {
    LoggedTracer.reset();
    CommandScheduler.getInstance().run();
    LoggedTracer.record("Scheduler");
  }

  @Override
  public void disabledInit() {
    if (autos != null) autos.cancel();
    stopAll();
  }

  @Override
  public void disabledPeriodic() {
    if (autos != null) autos.prepareWhileDisabled();
  }

  @Override
  public void autonomousInit() {
    autos.startSelected();
  }

  @Override
  public void autonomousExit() {
    autos.cancel();
  }

  @Override
  public void teleopInit() {
    autos.cancel();
    vision.setEnabled(true);
  }

  @Override
  public void testInit() {
    CommandScheduler.getInstance().cancelAll();
    stopAll();
  }

  @Override
  public void simulationInit() {
    if (mode == RuntimeConfig.Mode.SIM)
      DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
  }

  public static Set<Subsystem> actuators() {
    return Set.of(drive, roller, feeder, elevator, arm);
  }

  public static void stopAll() {
    if (drive != null) drive.stopModules();
    if (roller != null) roller.stop();
    if (feeder != null) feeder.stop();
    if (elevator != null) {
      elevator.abortHoming();
      elevator.stop();
    }
    if (arm != null) arm.stop();
  }

  @Override
  public void close() {
    CommandScheduler.getInstance().cancelAll();
    stopAll();
    if (vision != null) vision.close();
    if (drive != null) drive.close();
    if (roller != null) roller.close();
    if (feeder != null) feeder.close();
    if (elevator != null) elevator.close();
    if (arm != null) arm.close();
    Logger.end();
    super.close();
  }
}
