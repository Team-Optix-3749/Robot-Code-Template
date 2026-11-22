package frc.robot.subsystems.drive;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import frc.robot.config.DriveConstants;
import frc.robot.config.RobotHardware;
import frc.robot.utils.MiscUtils;
import frc.robot.utils.SparkUtils;

public final class ModuleIOSpark implements ModuleIO {
  private final SparkMax drive, turn;
  private final CANcoder absolute;
  private final com.ctre.phoenix6.StatusSignal<edu.wpi.first.units.measure.Angle> angle;
  private final boolean configured;

  public ModuleIOSpark(int index) {
    drive = new SparkMax(RobotHardware.DRIVE_IDS[index], MotorType.kBrushless);
    turn = new SparkMax(RobotHardware.TURN_IDS[index], MotorType.kBrushless);
    absolute = new CANcoder(RobotHardware.CANCODER_IDS[index]);
    var dc = new SparkMaxConfig();
    dc.inverted(DriveConstants.DRIVE_INVERTED[index])
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(DriveConstants.DRIVE_CURRENT_LIMIT_AMPS);
    double metersPerRotation =
        2 * Math.PI * DriveConstants.WHEEL_RADIUS_METERS / DriveConstants.DRIVE_GEAR_RATIO;
    dc.encoder
        .positionConversionFactor(metersPerRotation)
        .velocityConversionFactor(metersPerRotation / 60);
    var tc = new SparkMaxConfig();
    tc.inverted(DriveConstants.TURN_INVERTED[index])
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(DriveConstants.TURN_CURRENT_LIMIT_AMPS);
    tc.encoder.velocityConversionFactor(2 * Math.PI / DriveConstants.TURN_GEAR_RATIO / 60);
    var ac = new CANcoderConfiguration();
    ac.MagnetSensor.MagnetOffset = -DriveConstants.ABSOLUTE_OFFSETS_ROTATIONS[index];
    ac.MagnetSensor.SensorDirection =
        DriveConstants.CANCODER_INVERTED[index]
            ? SensorDirectionValue.Clockwise_Positive
            : SensorDirectionValue.CounterClockwise_Positive;
    boolean canConfigured = absolute.getConfigurator().apply(ac).isOK();
    boolean driveConfigured = SparkUtils.configure(drive, dc);
    boolean turnConfigured = SparkUtils.configure(turn, tc);
    configured = canConfigured && driveConfigured && turnConfigured && DriveConstants.CALIBRATED;
    angle = absolute.getAbsolutePosition();
    BaseStatusSignal.setUpdateFrequencyForAll(50, angle);
  }

  @Override
  public void updateInputs(ModuleInputs inputs) {
    var pos = SparkUtils.read(drive, drive.getEncoder()::getPosition);
    var vel = SparkUtils.read(drive, drive.getEncoder()::getVelocity);
    var driveCurrent = SparkUtils.read(drive, drive::getOutputCurrent);
    var driveOutput = SparkUtils.readAppliedVoltage(drive);
    var turnVel = SparkUtils.read(turn, turn.getEncoder()::getVelocity);
    var turnCurrent = SparkUtils.read(turn, turn::getOutputCurrent);
    var turnOutput = SparkUtils.readAppliedVoltage(turn);
    inputs.driveConnected =
        pos.valid() && vel.valid() && driveCurrent.valid() && driveOutput.valid();
    inputs.turnConnected = turnVel.valid() && turnCurrent.valid() && turnOutput.valid();
    var driveStatus = SparkUtils.readStatus(drive);
    var turnStatus = SparkUtils.readStatus(turn);
    inputs.driveConnected &= driveStatus.valid();
    inputs.turnConnected &= turnStatus.valid();
    inputs.hardwareFault = driveStatus.hardwareFault() || turnStatus.hardwareFault();
    inputs.resetDetected = driveStatus.resetDetected() || turnStatus.resetDetected();
    inputs.driveFaultBits = driveStatus.faultBits();
    inputs.turnFaultBits = turnStatus.faultBits();
    inputs.driveWarningBits = driveStatus.warningBits();
    inputs.turnWarningBits = turnStatus.warningBits();
    inputs.absoluteConnected = angle.refresh().getStatus().isOK();
    inputs.absoluteLatencySeconds = angle.getTimestamp().getLatency();
    inputs.configured = configured;
    inputs.drivePositionMeters = pos.value();
    inputs.driveVelocityMps = vel.value();
    inputs.turnPositionRad = angle.getValueAsDouble() * 2 * Math.PI;
    inputs.turnVelocityRadPerSec = turnVel.value();
    inputs.driveAppliedVolts = driveOutput.value();
    inputs.turnAppliedVolts = turnOutput.value();
    inputs.driveCurrentAmps = driveCurrent.value();
    inputs.turnCurrentAmps = turnCurrent.value();
  }

  @Override
  public void setVoltage(double driveVolts, double turnVolts) {
    drive.setVoltage(MiscUtils.voltageClamp(driveVolts));
    turn.setVoltage(MiscUtils.voltageClamp(turnVolts));
  }

  @Override
  public boolean setBrakeMode(boolean brake) {
    var config = new SparkMaxConfig();
    config.idleMode(brake ? IdleMode.kBrake : IdleMode.kCoast);
    boolean driveOk = SparkUtils.setIdleMode(drive, config);
    boolean turnOk = SparkUtils.setIdleMode(turn, config);
    return driveOk && turnOk;
  }

  @Override
  public void close() {
    drive.close();
    turn.close();
    absolute.close();
  }
}
