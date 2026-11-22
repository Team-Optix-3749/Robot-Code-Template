package frc.robot.subsystems.arm;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.MathUtil;
import frc.robot.utils.MiscUtils;
import frc.robot.utils.SparkUtils;

/** Assumes a directly geared, one-turn duty-cycle encoder on the arm shaft, connected to Spark. */
public final class ArmIOSpark implements ArmIO {
  private final SparkMax motor;
  private final boolean configured;

  public ArmIOSpark(int canId) {
    motor = new SparkMax(canId, MotorType.kBrushless);
    var config = new SparkMaxConfig();
    config
        .inverted(ArmConstants.INVERTED)
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(ArmConstants.CURRENT_LIMIT_AMPS);
    config
        .absoluteEncoder
        .positionConversionFactor(2 * Math.PI)
        .velocityConversionFactor(2 * Math.PI / 60)
        .zeroOffset(ArmConstants.ABSOLUTE_ZERO_OFFSET_ROTATIONS)
        .inverted(ArmConstants.ABSOLUTE_INVERTED);
    configured = SparkUtils.configure(motor, config);
  }

  @Override
  public void updateInputs(ArmInputs inputs) {
    var position = SparkUtils.read(motor, motor.getAbsoluteEncoder()::getPosition);
    var velocity = SparkUtils.read(motor, motor.getAbsoluteEncoder()::getVelocity);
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
    inputs.absoluteValid =
        inputs.connected && !status.sensorWarning() && ArmConstants.ABSOLUTE_CALIBRATED;
    inputs.positionRad = MathUtil.angleModulus(position.value());
    inputs.velocityRadPerSec = velocity.value();
    inputs.appliedVolts = output.value();
    inputs.currentAmps = current.value();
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
