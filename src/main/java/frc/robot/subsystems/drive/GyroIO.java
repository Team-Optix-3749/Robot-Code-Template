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

  /** Writes yaw radians and its source timestamp token into {@code row} and {@code timestamps}. */
  default boolean readOdometry(double[] row, int offset, long[] timestamps, int timestampOffset) {
    return false;
  }

  default void setSimYawRate(double radiansPerSecond) {}

  @Override
  default void close() {}
}
