package frc.robot.subsystems.drive;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.util.Signal;
import frc.robot.config.DriveConstants;
import frc.robot.config.RobotHardware;
import frc.robot.utils.MiscUtils;
import frc.robot.utils.SparkUtils;
import org.wpilib.units.measure.Angle;

public final class ModuleIOSpark implements ModuleIO {
  private final SparkMax drive, turn;
  private final CANcoder absolute;
  private final com.ctre.phoenix6.StatusSignal<Angle> angle;
  private final boolean absoluteRateConfigured;
  private final boolean configured;

  public ModuleIOSpark(int index) {
    drive =
        new SparkMax(
            RobotHardware.DRIVE_CAN_PORT, RobotHardware.DRIVE_IDS[index], MotorType.kBrushless);
    turn =
        new SparkMax(
            RobotHardware.DRIVE_CAN_PORT, RobotHardware.TURN_IDS[index], MotorType.kBrushless);
    absolute =
        new CANcoder(RobotHardware.CANCODER_IDS[index], new CANBus(RobotHardware.DRIVE_CAN_PORT));
    var dc = new SparkMaxConfig();
    dc.inverted(DriveConstants.DRIVE_INVERTED[index])
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(DriveConstants.DRIVE_CURRENT_LIMIT_AMPS);
    dc.signals.primaryEncoderPositionAlwaysOn(true).primaryEncoderPositionPeriodMs(10);
    var tc = new SparkMaxConfig();
    tc.inverted(DriveConstants.TURN_INVERTED[index])
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(DriveConstants.TURN_CURRENT_LIMIT_AMPS);
    tc.signals.primaryEncoderPositionAlwaysOn(true).primaryEncoderPositionPeriodMs(10);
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
    absoluteRateConfigured = BaseStatusSignal.setUpdateFrequencyForAll(100, angle).isOK();
  }

  @Override
  public void updateInputs(ModuleInputs inputs) {
    var pos = drive.getEncoder().getPosition();
    var vel = drive.getEncoder().getVelocity();
    var driveCurrent = drive.getOutputCurrent();
    var driveOutput = SparkUtils.readAppliedVoltage(drive);
    var turnPos = turn.getEncoder().getPosition();
    var turnVel = turn.getEncoder().getVelocity();
    var turnCurrent = turn.getOutputCurrent();
    var turnOutput = SparkUtils.readAppliedVoltage(turn);
    double drivePosition = pos.get(Double.NaN);
    double turnPosition = turnPos.get(Double.NaN);
    inputs.driveConnected =
        pos.isValid()
            && vel.isValid()
            && driveCurrent.isValid()
            && driveOutput.valid()
            && Double.isFinite(drivePosition);
    inputs.turnConnected =
        turnPos.isValid()
            && turnVel.isValid()
            && turnCurrent.isValid()
            && turnOutput.valid()
            && Double.isFinite(turnPosition);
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
    var absoluteStatus = angle.refresh();
    double absoluteTurns = angle.getValueAsDouble();
    inputs.absoluteConnected =
        absoluteRateConfigured
            && absoluteStatus.getStatus().isOK()
            && Double.isFinite(absoluteTurns);
    inputs.absoluteLatencySeconds = absoluteStatus.getTimestamp().getLatency();
    inputs.configured = configured;
    inputs.drivePositionMeters =
        drivePosition
            * 2
            * Math.PI
            * DriveConstants.WHEEL_RADIUS_METERS
            / DriveConstants.DRIVE_GEAR_RATIO;
    inputs.driveVelocityMps =
        vel.get(Double.NaN)
            * 2
            * Math.PI
            * DriveConstants.WHEEL_RADIUS_METERS
            / DriveConstants.DRIVE_GEAR_RATIO
            / 60;
    inputs.turnPositionRad = absoluteTurns * 2 * Math.PI;
    inputs.turnVelocityRadPerSec =
        turnVel.get(Double.NaN) * 2 * Math.PI / DriveConstants.TURN_GEAR_RATIO / 60;
    inputs.driveAppliedVolts = driveOutput.value();
    inputs.turnAppliedVolts = turnOutput.value();
    inputs.driveCurrentAmps = driveCurrent.get(Double.NaN);
    inputs.turnCurrentAmps = turnCurrent.get(Double.NaN);
  }

  @Override
  public boolean readOdometry(double[] row, int offset, long[] timestamps, int timestampOffset) {
    Signal<Double> drivePosition = drive.getEncoder().getPosition();
    boolean driveSignalValid = drivePosition.isValid();
    double driveMeters =
        driveSignalValid
            ? drivePosition.get(Double.NaN)
                * 2
                * Math.PI
                * DriveConstants.WHEEL_RADIUS_METERS
                / DriveConstants.DRIVE_GEAR_RATIO
            : Double.NaN;
    long driveTimestamp = driveSignalValid ? drivePosition.getTimestamp() : Long.MIN_VALUE;

    var absoluteStatus = angle.refresh();
    boolean absoluteSignalValid = absoluteStatus.getStatus().isOK();
    double turnRad = absoluteSignalValid ? angle.getValueAsDouble() * 2 * Math.PI : Double.NaN;
    double latency = absoluteStatus.getTimestamp().getLatency();
    boolean turnValid =
        absoluteRateConfigured
            && absoluteSignalValid
            && angle.getTimestamp().isValid()
            && Double.isFinite(turnRad)
            && Double.isFinite(latency)
            && latency >= 0
            && latency <= DriveConstants.MAX_SIGNAL_LATENCY_SECONDS;
    row[offset] = driveMeters;
    row[offset + 1] = turnRad;
    timestamps[timestampOffset] = driveTimestamp;
    timestamps[timestampOffset + 1] =
        turnValid ? Double.doubleToLongBits(angle.getTimestamp().getTime()) : Long.MIN_VALUE;
    return driveSignalValid && Double.isFinite(driveMeters) && driveTimestamp >= 0 && turnValid;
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
