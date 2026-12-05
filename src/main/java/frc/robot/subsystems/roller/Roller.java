package frc.robot.subsystems.roller;

import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Volts;

import frc.robot.config.RuntimeConfig;
import frc.robot.utils.MiscUtils;
import frc.robot.utils.TunableInput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.controller.PIDController;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Voltage;

/** Canonical continuous mechanism: modes, input cache, guarded output and command factories. */
public final class Roller extends SubsystemBase implements AutoCloseable {
  public enum ControlMode {
    STOPPED,
    VELOCITY,
    VOLTAGE
  }

  private final RollerIO io;
  private final RollerInputsAutoLogged inputs = new RollerInputsAutoLogged();
  private final String path;
  private final PIDController pid;
  private final double kV;
  private final TunableInput kP;
  private ControlMode mode = ControlMode.STOPPED;
  private double targetRadPerSec, requestedVolts, outputVolts;
  private String fault = "";

  public Roller(String name, int canId, boolean enabled, RuntimeConfig.Mode runtimeMode) {
    this(name, ioFor(canId, enabled, runtimeMode), runtimeMode);
  }

  private static RollerIO ioFor(int canId, boolean enabled, RuntimeConfig.Mode runtimeMode) {
    return switch (runtimeMode) {
      case REAL -> enabled ? new RollerIOSpark(canId) : new RollerIO() {};
      case SIM -> new RollerIOSim();
      case REPLAY -> new RollerIO() {};
    };
  }

  public Roller(String name, RollerIO io, RuntimeConfig.Mode runtimeMode) {
    this.io = io;
    path = "Roller/" + name;
    pid = new PIDController(RollerConstants.kP(runtimeMode), 0, 0);
    kV = RollerConstants.kV(runtimeMode);
    kP = new TunableInput(path + "/kP", RollerConstants.kP(runtimeMode), 0, 2);
    setName(name);
  }

  public boolean requestVelocity(AngularVelocity velocity) {
    double target = velocity.in(RadiansPerSecond);
    if (!Double.isFinite(target) || Math.abs(target) > RollerConstants.MAX_VELOCITY_RAD_PER_SEC) {
      stop();
      fault = "Invalid velocity request";
      return false;
    }
    if (mode != ControlMode.VELOCITY) pid.reset();
    targetRadPerSec = target;
    mode = ControlMode.VELOCITY;
    fault = "";
    return true;
  }

  public boolean requestVoltage(Voltage voltage) {
    double volts = voltage.in(Volts);
    if (!Double.isFinite(volts)) {
      stop();
      fault = "Invalid voltage request";
      return false;
    }
    requestedVolts = volts;
    mode = ControlMode.VOLTAGE;
    fault = "";
    return true;
  }

  /** Zero voltage, clear all retained requests. Zero velocity control is a different mode. */
  public void stop() {
    mode = ControlMode.STOPPED;
    targetRadPerSec = requestedVolts = outputVolts = 0;
    pid.reset();
    io.setVoltage(0);
  }

  public ControlMode getControlMode() {
    return mode;
  }

  public AngularVelocity getVelocity() {
    return RadiansPerSecond.of(inputs.velocityRadPerSec);
  }

  public boolean isHealthy() {
    return inputs.connected
        && inputs.configured
        && !inputs.hardwareFault
        && !inputs.resetDetected
        && MiscUtils.allFinite(
            inputs.positionRad, inputs.velocityRadPerSec, inputs.appliedVolts, inputs.currentAmps);
  }

  public boolean atGoal() {
    return mode == ControlMode.VELOCITY
        && isHealthy()
        && Math.abs(targetRadPerSec) > 1e-6
        && Math.abs(targetRadPerSec - inputs.velocityRadPerSec)
            <= RollerConstants.VELOCITY_TOLERANCE_RAD_PER_SEC;
  }

  public String getFault() {
    return fault;
  }

  public Command velocityCommand(AngularVelocity velocity) {
    return startEnd(() -> requestVelocity(velocity), this::stop).withName(getName() + " velocity");
  }

  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs(path, inputs);
    kP.ifChanged(pid::setP);
    if (RobotState.isDisabled()) stop();
    else if (!isHealthy()) {
      stop();
      fault = "Invalid or unavailable motor feedback/configuration";
    }
    outputVolts =
        switch (mode) {
          case STOPPED -> 0;
          case VOLTAGE -> requestedVolts;
          case VELOCITY ->
              pid.calculate(inputs.velocityRadPerSec, targetRadPerSec) + kV * targetRadPerSec;
        };
    outputVolts = MiscUtils.voltageClamp(outputVolts, RollerConstants.MAX_VOLTS);
    io.setVoltage(outputVolts);
    Logger.recordOutput(path + "/ControlMode", mode);
    Logger.recordOutput(path + "/TargetRadPerSec", targetRadPerSec);
    Logger.recordOutput(path + "/OutputVolts", outputVolts);
    Logger.recordOutput(path + "/AtGoal", atGoal());
    Logger.recordOutput(path + "/Fault", fault);
  }

  @Override
  public void close() {
    stop();
    io.close();
  }
}
