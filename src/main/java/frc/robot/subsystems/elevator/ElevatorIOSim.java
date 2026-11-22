package frc.robot.subsystems.elevator;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import frc.robot.config.RuntimeConfig;
import frc.robot.utils.MiscUtils;

public final class ElevatorIOSim implements ElevatorIO {
  private final ElevatorSim sim =
      new ElevatorSim(
          DCMotor.getNEO(1),
          ElevatorConstants.GEAR_RATIO,
          ElevatorConstants.MASS_KG,
          ElevatorConstants.DRUM_RADIUS_METERS,
          ElevatorConstants.MIN_METERS,
          ElevatorConstants.MAX_METERS,
          true,
          0);
  private double volts;

  @Override
  public void setVoltage(double volts) {
    this.volts = MiscUtils.voltageClamp(volts);
    sim.setInputVoltage(this.volts);
  }

  @Override
  public void updateInputs(ElevatorInputs inputs) {
    sim.update(RuntimeConfig.LOOP_SECONDS);
    inputs.connected = inputs.configured = true;
    inputs.positionMeters = sim.getPositionMeters();
    inputs.velocityMetersPerSec = sim.getVelocityMetersPerSecond();
    inputs.homeSwitch = sim.hasHitLowerLimit();
    inputs.appliedVolts = volts;
    inputs.currentAmps = Math.abs(sim.getCurrentDrawAmps());
  }
}
