package frc.robot.subsystems.roller;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import frc.robot.config.RuntimeConfig;
import frc.robot.utils.MiscUtils;

public final class RollerIOSim implements RollerIO {
  private final DCMotor motor = DCMotor.getNEO(1);
  private final FlywheelSim sim =
      new FlywheelSim(
          LinearSystemId.createFlywheelSystem(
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
    position += sim.getAngularVelocityRadPerSec() * RuntimeConfig.LOOP_SECONDS;
    inputs.connected = inputs.configured = true;
    inputs.positionRad = position;
    inputs.velocityRadPerSec = sim.getAngularVelocityRadPerSec();
    inputs.appliedVolts = volts;
    inputs.currentAmps = Math.abs(sim.getCurrentDrawAmps());
  }
}
