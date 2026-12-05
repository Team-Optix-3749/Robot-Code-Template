package frc.robot.subsystems.arm;

import frc.robot.config.RuntimeConfig;
import frc.robot.utils.MiscUtils;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.SingleJointedArmSim;

public final class ArmIOSim implements ArmIO {
  private final SingleJointedArmSim sim =
      new SingleJointedArmSim(
          DCMotor.getNEO(1),
          ArmConstants.GEAR_RATIO,
          ArmConstants.INERTIA_KG_M2,
          ArmConstants.LENGTH_METERS,
          ArmConstants.MIN_RAD,
          ArmConstants.MAX_RAD,
          true,
          0);
  private double volts;

  @Override
  public void setVoltage(double volts) {
    this.volts = MiscUtils.voltageClamp(volts);
    sim.setInputVoltage(this.volts);
  }

  @Override
  public void updateInputs(ArmInputs inputs) {
    sim.update(RuntimeConfig.LOOP_SECONDS);
    inputs.connected = inputs.configured = inputs.absoluteValid = true;
    inputs.positionRad = sim.getAngle();
    inputs.velocityRadPerSec = sim.getVelocity();
    inputs.appliedVolts = volts;
    inputs.currentAmps = Math.abs(sim.getCurrentDraw());
  }
}
