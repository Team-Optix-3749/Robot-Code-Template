package frc.robot.subsystems.arm;

import org.littletonrobotics.junction.AutoLog;

public interface ArmIO extends AutoCloseable {
  @AutoLog
  class ArmInputs {
    public boolean connected;
    public boolean configured;
    public boolean hardwareFault;
    public boolean resetDetected;
    public int faultBits;
    public int warningBits;
    public boolean absoluteValid;

    /** Zero radians = horizontal; positive raises the arm. No wrap within allowed travel. */
    public double positionRad;

    public double velocityRadPerSec;
    public double appliedVolts;
    public double currentAmps;
  }

  default void updateInputs(ArmInputs inputs) {}

  default void setVoltage(double volts) {}

  @Override
  default void close() {}
}
