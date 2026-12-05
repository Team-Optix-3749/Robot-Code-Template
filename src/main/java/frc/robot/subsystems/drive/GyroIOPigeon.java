package frc.robot.subsystems.drive;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.Pigeon2;
import frc.robot.config.DriveConstants;
import frc.robot.config.RobotHardware;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;

public final class GyroIOPigeon implements GyroIO {
  private final Pigeon2 pigeon;
  private final StatusSignal<Angle> yaw;
  private final StatusSignal<AngularVelocity> rate;
  private final boolean yawRateConfigured;

  public GyroIOPigeon(int canId) {
    pigeon = new Pigeon2(canId, new CANBus(RobotHardware.DRIVE_CAN_PORT));
    yaw = pigeon.getYaw();
    rate = pigeon.getAngularVelocityZWorld();
    yawRateConfigured = BaseStatusSignal.setUpdateFrequencyForAll(100, yaw).isOK();
    BaseStatusSignal.setUpdateFrequencyForAll(50, rate);
  }

  @Override
  public boolean readOdometry(double[] row, int offset, long[] timestamps, int timestampOffset) {
    var status = yaw.refresh();
    double yawRad = Math.toRadians(yaw.getValueAsDouble());
    double timestamp = yaw.getTimestamp().getTime();
    double latency = yaw.getTimestamp().getLatency();
    boolean valid =
        status.getStatus().isOK()
            && yawRateConfigured
            && yaw.getTimestamp().isValid()
            && Double.isFinite(yawRad)
            && Double.isFinite(timestamp)
            && Double.isFinite(latency)
            && latency >= 0
            && latency <= DriveConstants.MAX_SIGNAL_LATENCY_SECONDS;
    row[offset] = yawRad;
    timestamps[timestampOffset] = Double.doubleToLongBits(timestamp);
    return valid;
  }

  @Override
  public void updateInputs(GyroInputs inputs) {
    inputs.connected = yawRateConfigured && BaseStatusSignal.refreshAll(yaw, rate).isOK();
    inputs.yawRad = Math.toRadians(yaw.getValueAsDouble());
    inputs.yawVelocityRadPerSec = Math.toRadians(rate.getValueAsDouble());
    inputs.latencySeconds =
        Math.max(yaw.getTimestamp().getLatency(), rate.getTimestamp().getLatency());
  }

  @Override
  public void close() {
    pigeon.close();
  }
}
