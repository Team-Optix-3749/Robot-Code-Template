package frc.robot.testing;

import frc.robot.subsystems.arm.ArmIO;

public final class FakeArmIO implements ArmIO {
  public boolean connected = true, configured = true, absoluteValid = true;
  public double position, velocity, current, volts;
  public boolean hardwareFault, resetDetected;

  @Override
  public void updateInputs(ArmInputs inputs) {
    inputs.connected = connected;
    inputs.configured = configured;
    inputs.hardwareFault = hardwareFault;
    inputs.resetDetected = resetDetected;
    inputs.absoluteValid = absoluteValid;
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
