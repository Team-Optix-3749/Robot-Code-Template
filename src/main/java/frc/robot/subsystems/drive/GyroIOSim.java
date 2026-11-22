package frc.robot.subsystems.drive;

import frc.robot.config.RuntimeConfig;

public final class GyroIOSim implements GyroIO {
  private double yaw, rate;

  @Override
  public void setSimYawRate(double radiansPerSecond) {
    rate = radiansPerSecond;
  }

  @Override
  public void updateInputs(GyroInputs inputs) {
    yaw += rate * RuntimeConfig.LOOP_SECONDS;
    inputs.connected = true;
    inputs.yawRad = yaw;
    inputs.yawVelocityRadPerSec = rate;
    inputs.latencySeconds = 0;
  }
}
