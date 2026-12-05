package frc.robot.utils;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.util.Signal;
import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.DriverStationErrors;

/** REV-only helpers, not a second motor-controller API. */
public final class SparkUtils {
  private SparkUtils() {}

  /** Startup-only bounded retry. Never perform blocking configuration in a control loop. */
  public static boolean configure(SparkBase motor, SparkBaseConfig config) {
    REVLibError result = REVLibError.kError;
    for (int attempt = 0; attempt < 3; attempt++) {
      result =
          motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
      if (result == REVLibError.kOk) break;
    }
    // Clear the startup reset warning once; runtime reset warnings must not be silently cleared.
    if (result == REVLibError.kOk) result = motor.clearFaults();
    boolean ok = result == REVLibError.kOk;
    Logger.recordOutput("Hardware/Spark" + motor.getDeviceId() + "/Configured", ok);
    if (!ok)
      DriverStationErrors.reportError(
          "Spark " + motor.getDeviceId() + " configuration failed: " + result, false);
    return ok;
  }

  /** Runtime changes are nonpersistent and report success to their caller. */
  public static boolean setIdleMode(SparkBase motor, SparkBaseConfig config) {
    return motor.configure(
            config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters)
        == REVLibError.kOk;
  }

  public record Reading(double value, boolean valid) {}

  public record Status(
      int faultBits, int warningBits, boolean sensorWarning, boolean resetDetected, boolean valid) {
    public boolean hardwareFault() {
      return faultBits != 0 || sensorWarning;
    }
  }

  public static Status readStatus(SparkBase motor) {
    var faults = motor.getFaults();
    var warnings = motor.getWarnings();
    if (!faults.isValid() || !warnings.isValid()) return new Status(0, 0, false, false, false);
    var fault = faults.get();
    var warning = warnings.get();
    if (fault == null || warning == null) return new Status(0, 0, false, false, false);
    return new Status(
        fault.rawBits,
        warning.rawBits,
        warning.sensor,
        warning.hasReset,
        motor.getLastError() == REVLibError.kOk);
  }

  /** Do not let a later successful getter hide an earlier failed bus-voltage read. */
  public static Reading readAppliedVoltage(SparkBase motor) {
    Reading bus = read(motor.getBusVoltage());
    Reading duty = read(motor.getAppliedOutput());
    double volts = bus.value() * duty.value();
    return new Reading(volts, bus.valid() && duty.valid() && Double.isFinite(volts));
  }

  public static Reading read(Signal<Double> signal) {
    double value = signal.get(Double.NaN);
    return new Reading(value, signal.isValid() && Double.isFinite(value));
  }
}
