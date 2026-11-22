package frc.robot.subsystems.drive;

import org.littletonrobotics.junction.AutoLog;

public interface GyroIO extends AutoCloseable {
  @AutoLog
  class GyroInputs {
    public boolean connected;
    public double yawRad;
    public double yawVelocityRadPerSec;
    public double latencySeconds;
  }

  default void updateInputs(GyroInputs inputs) {}

  default void setSimYawRate(double radiansPerSecond) {}

  @Override
  default void close() {}
}
