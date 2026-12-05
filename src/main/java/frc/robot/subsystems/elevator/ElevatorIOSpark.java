package frc.robot.subsystems.elevator;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import frc.robot.config.RobotHardware;
import frc.robot.utils.MiscUtils;
import frc.robot.utils.SparkUtils;
import org.wpilib.hardware.discrete.DigitalInput;

public final class ElevatorIOSpark implements ElevatorIO {
  private final SparkMax motor;
  private final DigitalInput home;
  private final boolean configured;

  public ElevatorIOSpark(int canId, int homeSwitchDio) {
    motor = new SparkMax(RobotHardware.MECHANISM_CAN_PORT, canId, MotorType.kBrushless);
    home = new DigitalInput(homeSwitchDio);
    var config = new SparkMaxConfig();
    config
        .inverted(ElevatorConstants.INVERTED)
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(ElevatorConstants.CURRENT_LIMIT_AMPS);
    configured = SparkUtils.configure(motor, config);
  }

  @Override
  public void updateInputs(ElevatorInputs inputs) {
    var position = motor.getEncoder().getPosition();
    var velocity = motor.getEncoder().getVelocity();
    var current = motor.getOutputCurrent();
    var output = SparkUtils.readAppliedVoltage(motor);
    var status = SparkUtils.readStatus(motor);
    double positionTurns = position.get(Double.NaN);
    double velocityRpm = velocity.get(Double.NaN);
    double currentAmps = current.get(Double.NaN);
    inputs.connected =
        position.isValid()
            && velocity.isValid()
            && current.isValid()
            && output.valid()
            && status.valid()
            && Double.isFinite(positionTurns)
            && Double.isFinite(velocityRpm)
            && Double.isFinite(currentAmps);
    inputs.hardwareFault = status.hardwareFault();
    inputs.resetDetected = status.resetDetected();
    inputs.faultBits = status.faultBits();
    inputs.warningBits = status.warningBits();
    inputs.configured = configured;
    inputs.homeSwitch = !home.get();
    double metersPerTurn =
        2 * Math.PI * ElevatorConstants.DRUM_RADIUS_METERS / ElevatorConstants.GEAR_RATIO;
    inputs.positionMeters = positionTurns * metersPerTurn;
    inputs.velocityMetersPerSec = velocityRpm * metersPerTurn / 60;
    inputs.appliedVolts = output.value();
    inputs.currentAmps = currentAmps;
  }

  @Override
  public void setVoltage(double volts) {
    motor.setVoltage(MiscUtils.voltageClamp(volts));
  }

  @Override
  public void close() {
    motor.close();
    home.close();
  }
}
