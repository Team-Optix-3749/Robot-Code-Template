package frc.robot.subsystems.arm;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import frc.robot.config.RobotHardware;
import frc.robot.utils.MiscUtils;
import frc.robot.utils.SparkUtils;
import org.wpilib.math.util.MathUtil;

/** Assumes a directly geared, one-turn duty-cycle encoder on the arm shaft, connected to Spark. */
public final class ArmIOSpark implements ArmIO {
  private final SparkMax motor;
  private final boolean configured;

  public ArmIOSpark(int canId) {
    motor = new SparkMax(RobotHardware.MECHANISM_CAN_PORT, canId, MotorType.kBrushless);
    var config = new SparkMaxConfig();
    config
        .inverted(ArmConstants.INVERTED)
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(ArmConstants.CURRENT_LIMIT_AMPS);
    configured = SparkUtils.configure(motor, config);
  }

  @Override
  public void updateInputs(ArmInputs inputs) {
    var position = motor.getAbsoluteEncoder().getPosition();
    var velocity = motor.getAbsoluteEncoder().getVelocity();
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
    inputs.absoluteValid =
        inputs.connected && !status.sensorWarning() && ArmConstants.ABSOLUTE_CALIBRATED;
    inputs.positionRad = MathUtil.angleModulus(positionTurns * 2 * Math.PI);
    inputs.velocityRadPerSec = velocityRpm * 2 * Math.PI / 60;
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
  }
}
