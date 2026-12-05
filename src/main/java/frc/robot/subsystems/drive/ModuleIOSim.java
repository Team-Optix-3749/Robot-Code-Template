package frc.robot.subsystems.drive;

import frc.robot.config.DriveConstants;
import frc.robot.config.RuntimeConfig;
import frc.robot.utils.MiscUtils;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;

/** Mechanism development model, not tire/contact or driver-practice simulation. */
public final class ModuleIOSim implements ModuleIO {
  private final DCMotor motor = DCMotor.getNEO(1);
  private final DCMotorSim drive =
      new DCMotorSim(
          Models.singleJointedArmFromPhysicalConstants(
              motor, 0.025, DriveConstants.DRIVE_GEAR_RATIO),
          motor);
  private final DCMotorSim turn =
      new DCMotorSim(
          Models.singleJointedArmFromPhysicalConstants(
              motor, 0.004, DriveConstants.TURN_GEAR_RATIO),
          motor);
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
    inputs.drivePositionMeters = drive.getAngularPosition() * DriveConstants.WHEEL_RADIUS_METERS;
    inputs.driveVelocityMps = drive.getAngularVelocity() * DriveConstants.WHEEL_RADIUS_METERS;
    inputs.turnPositionRad = turn.getAngularPosition();
    inputs.turnVelocityRadPerSec = turn.getAngularVelocity();
    inputs.driveAppliedVolts = driveVolts;
    inputs.turnAppliedVolts = turnVolts;
    inputs.driveCurrentAmps = Math.abs(drive.getCurrentDraw());
    inputs.turnCurrentAmps = Math.abs(turn.getCurrentDraw());
    inputs.absoluteLatencySeconds = 0;
  }
}
