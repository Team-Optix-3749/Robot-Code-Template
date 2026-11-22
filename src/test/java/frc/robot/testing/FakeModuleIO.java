package frc.robot.testing;

import frc.robot.subsystems.drive.ModuleIO;

public final class FakeModuleIO implements ModuleIO {
  public boolean connected = true, configured = true;
  public double position, velocity, angle, angleVelocity, driveVolts, turnVolts, latency;
  public boolean brake, hardwareFault, resetDetected;

  @Override
  public void updateInputs(ModuleInputs inputs) {
    inputs.driveConnected = inputs.turnConnected = inputs.absoluteConnected = connected;
    inputs.configured = configured;
    inputs.hardwareFault = hardwareFault;
    inputs.resetDetected = resetDetected;
    inputs.drivePositionMeters = position;
    inputs.driveVelocityMps = velocity;
    inputs.turnPositionRad = angle;
    inputs.turnVelocityRadPerSec = angleVelocity;
    inputs.driveAppliedVolts = driveVolts;
    inputs.turnAppliedVolts = turnVolts;
    inputs.absoluteLatencySeconds = latency;
  }

  @Override
  public void setVoltage(double driveVolts, double turnVolts) {
    this.driveVolts = driveVolts;
    this.turnVolts = turnVolts;
  }

  @Override
  public boolean setBrakeMode(boolean brake) {
    this.brake = brake;
    return true;
  }
}
