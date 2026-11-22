package frc.robot.utils;

import frc.robot.config.RuntimeConfig;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

/** Logged, range-checked tuning. No raw motor override is hidden in a dashboard boolean. */
public final class TunableInput {
  private final String key;
  private final double defaultValue, min, max;
  private final DoubleSupplier read;
  private double lastApplied = Double.NaN;

  public TunableInput(String key, double defaultValue, double min, double max) {
    this(key, defaultValue, min, max, new LoggedNetworkNumber("/Tuning/" + key, defaultValue)::get);
  }

  // The supplier seam also allows deterministic tests without starting the global logger.
  public TunableInput(
      String key, double defaultValue, double min, double max, DoubleSupplier read) {
    if (!MiscUtils.allFinite(defaultValue, min, max) || min > defaultValue || defaultValue > max)
      throw new IllegalArgumentException("Invalid tuning bounds: " + key);
    this.key = key;
    this.defaultValue = defaultValue;
    this.min = min;
    this.max = max;
    this.read = read;
  }

  public double get() {
    double value = RuntimeConfig.TUNING_ENABLED ? read.getAsDouble() : defaultValue;
    boolean valid = Double.isFinite(value) && value >= min && value <= max;
    Logger.recordOutput("TuningStatus/" + key + "/Valid", valid);
    return valid ? value : defaultValue;
  }

  public void ifChanged(DoubleConsumer apply) {
    double value = get();
    if (Double.compare(value, lastApplied) != 0) {
      apply.accept(value);
      lastApplied = value;
    }
  }
}
