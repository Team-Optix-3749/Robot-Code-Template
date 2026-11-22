package frc.robot.subsystems.elevator;

import org.littletonrobotics.junction.AutoLog;

public interface ElevatorIO extends AutoCloseable {
  @AutoLog
  class ElevatorInputs {
    public boolean connected;
    public boolean configured;
    public boolean hardwareFault;
    public boolean resetDetected;
    public int faultBits;
    public int warningBits;
    public boolean homeSwitch;

    /** Raw relative encoder position, before the subsystem's logged reference offset. */
    public double positionMeters;

    public double velocityMetersPerSec;
    public double appliedVolts;
    public double currentAmps;
  }

  default void updateInputs(ElevatorInputs inputs) {}

  default void setVoltage(double volts) {}

  @Override
  default void close() {}
}
