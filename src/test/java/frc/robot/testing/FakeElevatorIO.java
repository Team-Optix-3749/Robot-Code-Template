package frc.robot.testing;

import frc.robot.subsystems.elevator.ElevatorIO;

public final class FakeElevatorIO implements ElevatorIO {
  public boolean connected = true, configured = true, homeSwitch;
  public double position, velocity, current, volts;
  public boolean hardwareFault, resetDetected;

  @Override
  public void updateInputs(ElevatorInputs inputs) {
    inputs.connected = connected;
    inputs.configured = configured;
    inputs.hardwareFault = hardwareFault;
    inputs.resetDetected = resetDetected;
    inputs.homeSwitch = homeSwitch;
    inputs.positionMeters = position;
    inputs.velocityMetersPerSec = velocity;
    inputs.currentAmps = current;
    inputs.appliedVolts = volts;
  }

  @Override
  public void setVoltage(double volts) {
    this.volts = volts;
  }
}
