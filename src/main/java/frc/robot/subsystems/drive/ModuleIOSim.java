package frc.robot.subsystems.drive;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.config.DriveConstants;
import frc.robot.config.RuntimeConfig;
import frc.robot.utils.MiscUtils;

/** Mechanism development model, not tire/contact or driver-practice simulation. */
public final class ModuleIOSim implements ModuleIO {
  private final DCMotor motor = DCMotor.getNEO(1);
  private final DCMotorSim drive =
      new DCMotorSim(
          LinearSystemId.createDCMotorSystem(motor, 0.025, DriveConstants.DRIVE_GEAR_RATIO), motor);
  private final DCMotorSim turn =
      new DCMotorSim(
          LinearSystemId.createDCMotorSystem(motor, 0.004, DriveConstants.TURN_GEAR_RATIO), motor);
  private double driveVolts, turnVolts;

  @Override
  public void setVoltage(double driveVolts, double turnVolts) {
    this.driveVolts = MiscUtils.voltageClamp(driveVolts);
    this.turnVolts = MiscUtils.voltageClamp(turnVolts);
    drive.setInputVoltage(this.driveVolts);
    turn.setInputVoltage(this.turnVolts);
  }

  @Override
  public void updateInputs(ModuleInputs inputs) {
    drive.update(RuntimeConfig.LOOP_SECONDS);
    turn.update(RuntimeConfig.LOOP_SECONDS);
    inputs.driveConnected =
        inputs.turnConnected = inputs.absoluteConnected = inputs.configured = true;
    inputs.drivePositionMeters = drive.getAngularPositionRad() * DriveConstants.WHEEL_RADIUS_METERS;
    inputs.driveVelocityMps =
        drive.getAngularVelocityRadPerSec() * DriveConstants.WHEEL_RADIUS_METERS;
    inputs.turnPositionRad = turn.getAngularPositionRad();
    inputs.turnVelocityRadPerSec = turn.getAngularVelocityRadPerSec();
    inputs.driveAppliedVolts = driveVolts;
    inputs.turnAppliedVolts = turnVolts;
    inputs.driveCurrentAmps = Math.abs(drive.getCurrentDrawAmps());
    inputs.turnCurrentAmps = Math.abs(turn.getCurrentDrawAmps());
    inputs.absoluteLatencySeconds = 0;
  }
}
