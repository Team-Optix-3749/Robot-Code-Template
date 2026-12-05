package frc.robot.subsystems.elevator;

import static org.wpilib.units.Units.Meters;

import frc.robot.config.RobotHardware;
import frc.robot.config.RuntimeConfig;
import frc.robot.utils.MiscUtils;
import frc.robot.utils.ReferenceSource;
import frc.robot.utils.TunableInput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Distance;

/** Position goal, control mode and reference provenance are deliberately independent. */
public final class Elevator extends SubsystemBase implements AutoCloseable {
  public enum Goal {
    STOW(0.03),
    LOW(0.35),
    HIGH(0.9);
    public final double meters;

    Goal(double meters) {
      this.meters = meters;
    }
  }

  public enum ControlMode {
    STOPPED,
    POSITION,
    HOMING
  }

  private final ElevatorIO io;
  private final ElevatorInputsAutoLogged inputs = new ElevatorInputsAutoLogged();
  private final ProfiledPIDController controller;
  private final TunableInput kP;
  private final double kG;
  private ControlMode mode = ControlMode.STOPPED;
  private ReferenceSource reference = ReferenceSource.UNREFERENCED;
  private double offsetMeters, goalMeters, outputVolts, homeStarted;
  private String fault = "";

  public Elevator(RuntimeConfig.Mode runtimeMode) {
    this(ioFor(runtimeMode), runtimeMode);
  }

  private static ElevatorIO ioFor(RuntimeConfig.Mode runtimeMode) {
    return switch (runtimeMode) {
      case REAL ->
          RobotHardware.ELEVATOR_ENABLED
              ? new ElevatorIOSpark(RobotHardware.ELEVATOR_ID, RobotHardware.ELEVATOR_REFERENCE_DIO)
              : new ElevatorIO() {};
      case SIM -> new ElevatorIOSim();
      case REPLAY -> new ElevatorIO() {};
    };
  }

  public Elevator(ElevatorIO io, RuntimeConfig.Mode runtimeMode) {
    this.io = io;
    controller =
        new ProfiledPIDController(
            ElevatorConstants.kP(runtimeMode),
            0,
            0,
            new TrapezoidProfile.Constraints(
                ElevatorConstants.MAX_VELOCITY_MPS, ElevatorConstants.MAX_ACCEL_MPS2));
    kP = new TunableInput("Elevator/kP", ElevatorConstants.kP(runtimeMode), 0, 100);
    kG = ElevatorConstants.kG(runtimeMode);
  }

  public boolean requestGoal(Goal goal) {
    return requestPosition(Meters.of(goal.meters));
  }

  public boolean requestPosition(Distance position) {
    double target = position.in(Meters);
    if (!Double.isFinite(target)
        || target < ElevatorConstants.MIN_METERS
        || target > ElevatorConstants.MAX_METERS) {
      stop();
      fault = "Invalid position request";
      return false;
    }
    if (reference == ReferenceSource.UNREFERENCED || !isHealthy()) {
      stop();
      fault = "Position control requires healthy feedback and a valid reference";
      return false;
    }
    if (mode != ControlMode.POSITION) controller.reset(heightMeters(), inputs.velocityMetersPerSec);
    goalMeters = target;
    mode = ControlMode.POSITION;
    fault = "";
    return true;
  }

  public boolean hold() {
    return requestPosition(getHeight());
  }

  public void stop() {
    mode = ControlMode.STOPPED;
    outputVolts = 0;
    io.setVoltage(0);
  }

  public void requestHome() {
    stop();
    reference = ReferenceSource.UNREFERENCED;
    homeStarted = Timer.getTimestamp();
    mode = ControlMode.HOMING;
    fault = "";
  }

  public void abortHoming() {
    if (mode == ControlMode.HOMING) {
      stop();
      reference = ReferenceSource.UNREFERENCED;
      fault = "Homing interrupted";
    }
  }

  /** Explicit disabled-only recovery action. Caller must obtain operator confirmation. */
  public boolean assumePosition(Distance position, boolean operatorConfirmed) {
    return operatorConfirmed && establishReference(position, ReferenceSource.MANUAL_ASSUMPTION);
  }

  /** Call only with a unique, healthy, time-aligned absolute reconstruction while stationary. */
  public boolean seedReconstructedPosition(Distance position) {
    return establishReference(position, ReferenceSource.RECONSTRUCTED_ABSOLUTE);
  }

  private boolean establishReference(Distance position, ReferenceSource source) {
    double value = position.in(Meters);
    if (!RobotState.isDisabled()
        || !isHealthy()
        || !Double.isFinite(value)
        || value < ElevatorConstants.MIN_METERS
        || value > ElevatorConstants.MAX_METERS
        || Math.abs(inputs.velocityMetersPerSec) > ElevatorConstants.VELOCITY_TOLERANCE_MPS)
      return false;
    stop();
    offsetMeters = value - inputs.positionMeters;
    reference = source;
    fault = "";
    Logger.recordOutput("Elevator/ReferenceEvent", source.name());
    return true;
  }

  public Distance getHeight() {
    return Meters.of(heightMeters());
  }

  private double heightMeters() {
    return inputs.positionMeters + offsetMeters;
  }

  public ControlMode getControlMode() {
    return mode;
  }

  public ReferenceSource getReferenceSource() {
    return reference;
  }

  public String getFault() {
    return fault;
  }

  public boolean isHealthy() {
    return inputs.connected
        && inputs.configured
        && !inputs.hardwareFault
        && !inputs.resetDetected
        && MiscUtils.allFinite(
            inputs.positionMeters,
            inputs.velocityMetersPerSec,
            inputs.appliedVolts,
            inputs.currentAmps);
  }

  public boolean atGoal() {
    return mode == ControlMode.POSITION
        && reference != ReferenceSource.UNREFERENCED
        && isHealthy()
        && MiscUtils.atGoal(
            heightMeters(),
            goalMeters,
            inputs.velocityMetersPerSec,
            ElevatorConstants.POSITION_TOLERANCE_METERS,
            ElevatorConstants.VELOCITY_TOLERANCE_MPS);
  }

  public Command homeCommand() {
    return startEnd(this::requestHome, this::abortHoming)
        .until(() -> mode != ControlMode.HOMING)
        .withName("Home elevator");
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Elevator", inputs);
    kP.ifChanged(controller::setP);
    if (RobotState.isDisabled()) {
      abortHoming();
      stop();
    } else if (!isHealthy()) {
      stop();
      reference = ReferenceSource.UNREFERENCED;
      fault = "Invalid or unavailable feedback/configuration";
    }
    outputVolts = 0;
    if (mode == ControlMode.HOMING) {
      if (inputs.homeSwitch) {
        offsetMeters = ElevatorConstants.MIN_METERS - inputs.positionMeters;
        reference = ReferenceSource.VERIFIED_HOME;
        Logger.recordOutput("Elevator/ReferenceEvent", "VERIFIED_HOME");
        stop();
      } else if (Timer.getTimestamp() - homeStarted >= ElevatorConstants.HOMING_TIMEOUT_SECONDS) {
        stop();
        reference = ReferenceSource.UNREFERENCED;
        fault = "Homing timed out (no zero assumed)";
      } else outputVolts = ElevatorConstants.HOMING_VOLTS;
    } else if (mode == ControlMode.POSITION) {
      outputVolts = controller.calculate(heightMeters(), goalMeters) + kG;
    }
    outputVolts = MiscUtils.voltageClamp(outputVolts, ElevatorConstants.MAX_VOLTS);
    if (reference != ReferenceSource.UNREFERENCED)
      outputVolts =
          MiscUtils.applyDirectionalLimits(
              outputVolts,
              heightMeters(),
              ElevatorConstants.MIN_METERS,
              ElevatorConstants.MAX_METERS);
    if (inputs.homeSwitch && outputVolts < 0) outputVolts = 0;
    io.setVoltage(outputVolts);
    Logger.recordOutput("Elevator/ControlMode", mode);
    Logger.recordOutput("Elevator/ReferenceSource", reference);
    Logger.recordOutput("Elevator/ReferenceOffsetMeters", offsetMeters);
    Logger.recordOutput("Elevator/HeightMeters", heightMeters());
    Logger.recordOutput("Elevator/GoalMeters", goalMeters);
    Logger.recordOutput("Elevator/SetpointMeters", controller.getSetpoint().position);
    Logger.recordOutput("Elevator/OutputVolts", outputVolts);
    Logger.recordOutput("Elevator/AtGoal", atGoal());
    Logger.recordOutput("Elevator/Fault", fault);
  }

  @Override
  public void close() {
    stop();
    io.close();
  }
}
