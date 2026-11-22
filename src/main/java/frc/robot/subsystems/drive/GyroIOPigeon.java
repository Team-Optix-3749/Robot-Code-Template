package frc.robot.subsystems.drive;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.Pigeon2;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;

public final class GyroIOPigeon implements GyroIO {
  private final Pigeon2 pigeon;
  private final StatusSignal<Angle> yaw;
  private final StatusSignal<AngularVelocity> rate;

  public GyroIOPigeon(int canId) {
    pigeon = new Pigeon2(canId);
    yaw = pigeon.getYaw();
    rate = pigeon.getAngularVelocityZWorld();
    BaseStatusSignal.setUpdateFrequencyForAll(50, yaw, rate);
  }

  @Override
  public void updateInputs(GyroInputs inputs) {
    inputs.connected = BaseStatusSignal.refreshAll(yaw, rate).isOK();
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
