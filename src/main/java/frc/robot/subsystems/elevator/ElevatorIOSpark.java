package frc.robot.subsystems.elevator;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.wpilibj.DigitalInput;
import frc.robot.utils.MiscUtils;
import frc.robot.utils.SparkUtils;

public final class ElevatorIOSpark implements ElevatorIO {
  private final SparkMax motor;
  private final DigitalInput home;
  private final boolean configured;

  public ElevatorIOSpark(int canId, int homeSwitchDio) {
    motor = new SparkMax(canId, MotorType.kBrushless);
    home = new DigitalInput(homeSwitchDio);
    var config = new SparkMaxConfig();
    config
        .inverted(ElevatorConstants.INVERTED)
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(ElevatorConstants.CURRENT_LIMIT_AMPS);
    double metersPerRotation =
        2 * Math.PI * ElevatorConstants.DRUM_RADIUS_METERS / ElevatorConstants.GEAR_RATIO;
    config
        .encoder
        .positionConversionFactor(metersPerRotation)
        .velocityConversionFactor(metersPerRotation / 60);
    configured = SparkUtils.configure(motor, config);
  }

  @Override
  public void updateInputs(ElevatorInputs inputs) {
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
    inputs.homeSwitch = !home.get(); // Active-low example; verify wiring.
    inputs.positionMeters = position.value();
    inputs.velocityMetersPerSec = velocity.value();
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
    home.close();
  }
}
