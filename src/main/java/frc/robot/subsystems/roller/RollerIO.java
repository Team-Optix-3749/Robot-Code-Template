package frc.robot.subsystems.roller;

import org.littletonrobotics.junction.AutoLog;

public interface RollerIO extends AutoCloseable {
  @AutoLog
  class RollerInputs {
    public boolean connected;
    public boolean configured;
    public boolean hardwareFault;
    public boolean resetDetected;
    public int faultBits;
    public int warningBits;
    public double positionRad;
    public double velocityRadPerSec;
    public double appliedVolts;
    public double currentAmps;
  }

  default void updateInputs(RollerInputs inputs) {}

  default void setVoltage(double volts) {}

  @Override
  default void close() {}
}
