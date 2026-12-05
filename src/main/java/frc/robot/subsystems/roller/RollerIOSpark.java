package frc.robot.subsystems.roller;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import frc.robot.config.RobotHardware;
import frc.robot.utils.MiscUtils;
import frc.robot.utils.SparkUtils;

public final class RollerIOSpark implements RollerIO {
  private final SparkMax motor;
  private final boolean configured;

  public RollerIOSpark(int canId) {
    motor = new SparkMax(RobotHardware.MECHANISM_CAN_PORT, canId, MotorType.kBrushless);
    var config = new SparkMaxConfig();
    config
        .inverted(RollerConstants.INVERTED)
        .idleMode(IdleMode.kCoast)
        .smartCurrentLimit(RollerConstants.CURRENT_LIMIT_AMPS);
    configured = SparkUtils.configure(motor, config);
  }

  @Override
  public void updateInputs(RollerInputs inputs) {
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
    double radiansPerTurn = 2 * Math.PI / RollerConstants.GEAR_RATIO;
    inputs.positionRad = positionTurns * radiansPerTurn;
    inputs.velocityRadPerSec = velocityRpm * radiansPerTurn / 60;
    inputs.currentAmps = currentAmps;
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
