package frc.robot.subsystems.elevator;

import frc.robot.config.RuntimeConfig;
import frc.robot.utils.MiscUtils;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.ElevatorSim;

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
    inputs.positionMeters = sim.getPosition();
    inputs.velocityMetersPerSec = sim.getVelocity();
    inputs.homeSwitch = sim.hasHitLowerLimit();
    inputs.appliedVolts = volts;
    inputs.currentAmps = Math.abs(sim.getCurrentDraw());
  }
}
