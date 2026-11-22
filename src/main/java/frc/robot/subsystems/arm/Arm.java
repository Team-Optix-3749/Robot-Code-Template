package frc.robot.subsystems.arm;

import static edu.wpi.first.units.Units.Radians;

import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.config.RuntimeConfig;
import frc.robot.utils.MiscUtils;
import frc.robot.utils.ReferenceSource;
import frc.robot.utils.TunableInput;
import org.littletonrobotics.junction.Logger;

/** Absolute, limited-travel arm. Position goals do not also encode stopped/homing states. */
public final class Arm extends SubsystemBase implements AutoCloseable {
  public enum Goal {
    STOW(0),
    LOW(0.5),
    HIGH(1.3);
    public final double radians;

    Goal(double radians) {
      this.radians = radians;
    }
  }

  public enum ControlMode {
    STOPPED,
    POSITION
  }

  private final ArmIO io;
  private final ArmInputsAutoLogged inputs = new ArmInputsAutoLogged();
  private final ProfiledPIDController controller;
  private final TunableInput kP;
  private final double kG;
  private ControlMode mode = ControlMode.STOPPED;
  private ReferenceSource reference = ReferenceSource.UNREFERENCED;
  private double goalRad, outputVolts;
  private String fault = "";

  public Arm(ArmIO io, RuntimeConfig.Mode runtimeMode) {
    this.io = io;
    controller =
        new ProfiledPIDController(
            ArmConstants.kP(runtimeMode),
            0,
            0,
            new TrapezoidProfile.Constraints(
                ArmConstants.MAX_VELOCITY_RAD_PER_SEC, ArmConstants.MAX_ACCEL_RAD_PER_SEC2));
    kP = new TunableInput("Arm/kP", ArmConstants.kP(runtimeMode), 0, 100);
    kG = ArmConstants.kG(runtimeMode);
  }

  public boolean requestGoal(Goal goal) {
    return requestPosition(Radians.of(goal.radians));
  }

  public boolean requestPosition(Angle position) {
    double target = position.in(Radians);
    if (!Double.isFinite(target)
        || target < ArmConstants.MIN_RAD
        || target > ArmConstants.MAX_RAD) {
      stop();
      fault = "Invalid position request";
      return false;
    }
    if (!isHealthy() || reference == ReferenceSource.UNREFERENCED) {
      stop();
      fault = "Position control requires healthy calibrated absolute feedback";
      return false;
    }
    if (mode != ControlMode.POSITION)
      controller.reset(inputs.positionRad, inputs.velocityRadPerSec);
    goalRad = target;
    mode = ControlMode.POSITION;
    fault = "";
    return true;
  }

  public boolean hold() {
    return requestPosition(getAngle());
  }

  public void stop() {
    mode = ControlMode.STOPPED;
    outputVolts = 0;
    io.setVoltage(0);
  }

  public Angle getAngle() {
    return Radians.of(inputs.positionRad);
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
        && inputs.absoluteValid
        && MiscUtils.allFinite(
            inputs.positionRad, inputs.velocityRadPerSec, inputs.appliedVolts, inputs.currentAmps)
        && inputs.positionRad >= ArmConstants.MIN_RAD - 0.1
        && inputs.positionRad <= ArmConstants.MAX_RAD + 0.1;
  }

  public boolean atGoal() {
    return mode == ControlMode.POSITION
        && isHealthy()
        && reference != ReferenceSource.UNREFERENCED
        && MiscUtils.atGoal(
            inputs.positionRad,
            goalRad,
            inputs.velocityRadPerSec,
            ArmConstants.POSITION_TOLERANCE_RAD,
            ArmConstants.VELOCITY_TOLERANCE_RAD_PER_SEC);
  }

  public Command goalCommand(Goal goal) {
    return startEnd(() -> requestGoal(goal), this::stop).withName("Arm " + goal);
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Arm", inputs);
    kP.ifChanged(controller::setP);
    if (!isHealthy()) {
      stop();
      reference = ReferenceSource.UNREFERENCED;
      fault = "Invalid or uncalibrated absolute feedback/configuration";
    } else reference = ReferenceSource.ABSOLUTE_SENSOR;
    if (DriverStation.isDisabled()) stop();
    outputVolts =
        mode == ControlMode.POSITION
            ? controller.calculate(inputs.positionRad, goalRad) + kG * Math.cos(inputs.positionRad)
            : 0;
    outputVolts = MiscUtils.voltageClamp(outputVolts, ArmConstants.MAX_VOLTS);
    outputVolts =
        MiscUtils.applyDirectionalLimits(
            outputVolts, inputs.positionRad, ArmConstants.MIN_RAD, ArmConstants.MAX_RAD);
    io.setVoltage(outputVolts);
    Logger.recordOutput("Arm/ControlMode", mode);
    Logger.recordOutput("Arm/ReferenceSource", reference);
    Logger.recordOutput("Arm/GoalRad", goalRad);
    Logger.recordOutput("Arm/SetpointRad", controller.getSetpoint().position);
    Logger.recordOutput("Arm/OutputVolts", outputVolts);
    Logger.recordOutput("Arm/AtGoal", atGoal());
    Logger.recordOutput("Arm/Fault", fault);
  }

  @Override
  public void close() {
    stop();
    io.close();
  }
}
