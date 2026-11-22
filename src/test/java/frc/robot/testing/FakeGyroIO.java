package frc.robot.testing;

import frc.robot.subsystems.drive.GyroIO;

public final class FakeGyroIO implements GyroIO {
  public boolean connected = true;
  public double yaw, rate, latency;

  @Override
  public void updateInputs(GyroInputs inputs) {
    inputs.connected = connected;
    inputs.yawRad = yaw;
    inputs.yawVelocityRadPerSec = rate;
    inputs.latencySeconds = latency;
  }
}
