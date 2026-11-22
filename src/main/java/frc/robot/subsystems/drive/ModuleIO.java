package frc.robot.subsystems.drive;

import org.littletonrobotics.junction.AutoLog;

public interface ModuleIO extends AutoCloseable {
  @AutoLog
  class ModuleInputs {
    public boolean driveConnected;
    public boolean turnConnected;
    public boolean absoluteConnected;
    public boolean configured;
    public boolean hardwareFault;
    public boolean resetDetected;
    public int driveFaultBits;
    public int turnFaultBits;
    public int driveWarningBits;
    public int turnWarningBits;
    public double drivePositionMeters;
    public double driveVelocityMps;
    public double turnPositionRad;
    public double turnVelocityRadPerSec;
    public double driveAppliedVolts;
    public double turnAppliedVolts;
    public double driveCurrentAmps;
    public double turnCurrentAmps;
    public double absoluteLatencySeconds;
  }

  default void updateInputs(ModuleInputs inputs) {}

  default void setVoltage(double driveVolts, double turnVolts) {}

  default boolean setBrakeMode(boolean brake) {
    return true;
  }

  @Override
  default void close() {}
}
