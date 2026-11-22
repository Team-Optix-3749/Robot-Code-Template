package frc.robot.testing;

import frc.robot.subsystems.roller.RollerIO;

/**
 * Fake IO supplies measurements and captures requests; it does not pretend to be a physics model.
 */
public final class FakeRollerIO implements RollerIO {
  public boolean connected = true, configured = true;
  public double position, velocity, current, volts;
  public boolean hardwareFault, resetDetected;

  @Override
  public void updateInputs(RollerInputs inputs) {
    inputs.connected = connected;
    inputs.configured = configured;
    inputs.hardwareFault = hardwareFault;
    inputs.resetDetected = resetDetected;
    inputs.positionRad = position;
    inputs.velocityRadPerSec = velocity;
    inputs.currentAmps = current;
    inputs.appliedVolts = volts;
  }

  @Override
  public void setVoltage(double volts) {
    this.volts = volts;
  }
}
