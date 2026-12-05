package frc.robot.subsystems.roller;

import frc.robot.config.RuntimeConfig;
import frc.robot.utils.MiscUtils;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.FlywheelSim;

public final class RollerIOSim implements RollerIO {
  private final DCMotor motor = DCMotor.getNEO(1);
  private final FlywheelSim sim =
      new FlywheelSim(
          Models.flywheelFromPhysicalConstants(
              motor, RollerConstants.INERTIA_KG_M2, RollerConstants.GEAR_RATIO),
          motor);
  private double volts, position;

  @Override
  public void setVoltage(double volts) {
    this.volts = MiscUtils.voltageClamp(volts);
    sim.setInputVoltage(this.volts);
  }

  @Override
  public void updateInputs(RollerInputs inputs) {
    sim.update(RuntimeConfig.LOOP_SECONDS);
    position += sim.getAngularVelocity() * RuntimeConfig.LOOP_SECONDS;
    inputs.connected = inputs.configured = true;
    inputs.positionRad = position;
    inputs.velocityRadPerSec = sim.getAngularVelocity();
    inputs.appliedVolts = volts;
    inputs.currentAmps = Math.abs(sim.getCurrentDraw());
  }
}
