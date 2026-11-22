package frc.robot.subsystems.roller;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import frc.robot.utils.MiscUtils;
import frc.robot.utils.SparkUtils;

public final class RollerIOSpark implements RollerIO {
  private final SparkMax motor;
  private final boolean configured;

  public RollerIOSpark(int canId) {
    motor = new SparkMax(canId, MotorType.kBrushless);
    var config = new SparkMaxConfig();
    config
        .inverted(RollerConstants.INVERTED)
        .idleMode(IdleMode.kCoast)
        .smartCurrentLimit(RollerConstants.CURRENT_LIMIT_AMPS);
    config
        .encoder
        .positionConversionFactor(2 * Math.PI / RollerConstants.GEAR_RATIO)
        .velocityConversionFactor(2 * Math.PI / RollerConstants.GEAR_RATIO / 60);
    configured = SparkUtils.configure(motor, config);
  }

  @Override
  public void updateInputs(RollerInputs inputs) {
    var position = SparkUtils.read(motor, motor.getEncoder()::getPosition);
    var velocity = SparkUtils.read(motor, motor.getEncoder()::getVelocity);
    var current = SparkUtils.read(motor, motor::getOutputCurrent);
    var output = SparkUtils.readAppliedVoltage(motor);
    var status = SparkUtils.readStatus(motor);
    inputs.connected =
        position.valid() && velocity.valid() && current.valid() && output.valid() && status.valid();
    inputs.hardwareFault = status.hardwareFault();
    inputs.resetDetected = status.resetDetected();
    inputs.faultBits = status.faultBits();
    inputs.warningBits = status.warningBits();
    inputs.configured = configured;
    inputs.positionRad = position.value();
    inputs.velocityRadPerSec = velocity.value();
    inputs.currentAmps = current.value();
    inputs.appliedVolts = output.value();
  }

  @Override
  public void setVoltage(double volts) {
    motor.setVoltage(MiscUtils.voltageClamp(volts));
  }

  @Override
  public void close() {
    motor.close();
  }
}
