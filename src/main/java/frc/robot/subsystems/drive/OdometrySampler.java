package frc.robot.subsystems.drive;

import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.AutoLog;

/**
 * Fixed 32-row primitive ring of complete odometry rows. Every source timestamp token must change
 * between accepted rows; overflow discards the oldest whole row.
 */
final class OdometrySampler {
  static final int ROW_LENGTH = 10;
  private static final int CAPACITY_ROWS = 32;
  private static final double MAX_SAMPLE_SECONDS = 0.010;

  /** Row layout: timestamp, yaw, then drive meters/turn radians for FL, FR, BL, BR. */
  @AutoLog
  static class OdometryInputs {
    public int count;
    public double[] samples = new double[CAPACITY_ROWS * ROW_LENGTH];
    public long droppedSamples;
  }

  private final GyroIO gyro;
  private final ModuleIO[] modules;
  private final DoubleSupplier clock;
  private final double[] scratch = new double[ROW_LENGTH];
  private final long[] tokens = new long[9];
  private final long[] previousTokens = new long[9];
  private final double[] ring = new double[CAPACITY_ROWS * ROW_LENGTH];
  private int ringStart, ringRows;
  private boolean hasPrevious;
  private long droppedSamples;

  OdometrySampler(GyroIO gyro, ModuleIO[] modules, DoubleSupplier clock) {
    if (gyro == null || modules == null || modules.length != 4)
      throw new IllegalArgumentException("OdometrySampler requires FL, FR, BL, BR modules");
    this.gyro = gyro;
    this.modules = modules.clone();
    this.clock = clock;
  }

  int count() {
    return ringRows;
  }

  long droppedSamples() {
    return droppedSamples;
  }

  void clear() {
    ringStart = 0;
    ringRows = 0;
  }

  /** Reads all nine sources; callers hold the shared hardware lock. */
  boolean sample() {
    double start = clock.getAsDouble();
    boolean read =
        gyro.readOdometry(scratch, 1, tokens, 0)
            & modules[0].readOdometry(scratch, 2, tokens, 1)
            & modules[1].readOdometry(scratch, 4, tokens, 3)
            & modules[2].readOdometry(scratch, 6, tokens, 5)
            & modules[3].readOdometry(scratch, 8, tokens, 7);
    double end = clock.getAsDouble();
    scratch[0] = (start + end) / 2;
    if (!read
        || !Double.isFinite(start)
        || !Double.isFinite(end)
        || end < start
        || end - start > MAX_SAMPLE_SECONDS
        || !valid()) return false;
    System.arraycopy(tokens, 0, previousTokens, 0, 9);
    hasPrevious = true;
    append();
    return true;
  }

  /** Copies rows at or before the cutoff, in order, leaving later rows pending. */
  void drainThrough(double cutoffSeconds, OdometryInputs inputs) {
    int kept = 0;
    while (kept < ringRows && rowTime(kept) <= cutoffSeconds && kept < CAPACITY_ROWS) {
      System.arraycopy(
          ring,
          ((ringStart + kept) % CAPACITY_ROWS) * ROW_LENGTH,
          inputs.samples,
          kept * ROW_LENGTH,
          ROW_LENGTH);
      kept++;
    }
    for (int i = kept * ROW_LENGTH; i < inputs.samples.length; i++) inputs.samples[i] = 0;
    inputs.count = kept;
    inputs.droppedSamples = droppedSamples;
    if (kept > 0) {
      ringRows -= kept;
      ringStart = (ringStart + kept) % CAPACITY_ROWS;
    }
  }

  private boolean valid() {
    if (!Double.isFinite(scratch[0]) || scratch[0] <= 0) return false;
    for (double value : scratch) if (!Double.isFinite(value)) return false;
    for (long token : tokens) if (token <= 0) return false;
    if (!hasPrevious) return true;
    for (int i = 0; i < 9; i++) if (tokens[i] == previousTokens[i]) return false;
    return true;
  }

  private double rowTime(int index) {
    return ring[((ringStart + index) % CAPACITY_ROWS) * ROW_LENGTH];
  }

  private void append() {
    if (ringRows == CAPACITY_ROWS) {
      ringStart = (ringStart + 1) % CAPACITY_ROWS;
      ringRows--;
      droppedSamples++;
    }
    System.arraycopy(
        scratch, 0, ring, ((ringStart + ringRows) % CAPACITY_ROWS) * ROW_LENGTH, ROW_LENGTH);
    ringRows++;
  }
}
