package frc.robot.utils;

import java.math.BigInteger;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;

/**
 * Noise-aware two-absolute-encoder reconstruction. All coordinates are rotations. Unlike rounding
 * noisy measurements into integer CRT residues, this intersects their permissible phase intervals.
 * Exact rational gear relationships determine the combined repetition period.
 *
 * <p>Sensor model: reading = wrap(direction * mechanismRotations * numerator/denominator + offset).
 * Readings must be healthy and sufficiently time-aligned before calling resolve. This class never
 * writes an encoder or changes a subsystem's reference.
 */
public final class AbsolutePositionResolver {
  public record Encoder(
      long numerator,
      long denominator,
      int direction,
      double offsetRotations,
      double toleranceRotations) {
    public Encoder {
      if (numerator <= 0
          || denominator <= 0
          || (direction != 1 && direction != -1)
          || !MiscUtils.allFinite(offsetRotations, toleranceRotations)
          || toleranceRotations <= 0
          || toleranceRotations >= 0.25)
        throw new IllegalArgumentException(
            "Invalid encoder gearing, direction, offset or tolerance");
      long gcd =
          BigInteger.valueOf(numerator).gcd(BigInteger.valueOf(denominator)).longValueExact();
      numerator /= gcd;
      denominator /= gcd;
      offsetRotations = wrap(offsetRotations);
    }

    public double ratio() {
      return (double) numerator / denominator;
    }

    double phase(double reading) {
      return wrap(direction * (reading - offsetRotations));
    }
  }

  public enum Status {
    VALID,
    AMBIGUOUS,
    INCONSISTENT,
    INVALID_INPUT
  }

  public record Result(
      Status status,
      double positionRotations,
      double uncertaintyRotations,
      double firstErrorRotations,
      double secondErrorRotations,
      int candidates) {
    public boolean valid() {
      return status == Status.VALID;
    }
  }

  private record Interval(double low, double high) {}

  private final Encoder first, second;
  private final double min, max, period, positionEpsilon;

  public AbsolutePositionResolver(
      Encoder first, Encoder second, double minRotations, double maxRotations) {
    if (first == null
        || second == null
        || !MiscUtils.allFinite(minRotations, maxRotations)
        || minRotations >= maxRotations)
      throw new IllegalArgumentException("Invalid reconstruction range");
    this.first = first;
    this.second = second;
    min = minRotations;
    max = maxRotations;
    positionEpsilon = 8 * Math.ulp(Math.max(Math.abs(min), Math.abs(max)));
    // Bound enumeration and floating-point precision. Invalid configuration fails at construction.
    for (Encoder encoder : List.of(first, second)) {
      double magnitude = Math.max(Math.abs(min * encoder.ratio()), Math.abs(max * encoder.ratio()));
      if ((max - min) * encoder.ratio() > 10000 || magnitude > 1e10)
        throw new IllegalArgumentException(
            "Reconstruction range is too large for bounded phase search");
      if (encoder.toleranceRotations() < 32 * Math.ulp(Math.max(1, magnitude)))
        throw new IllegalArgumentException(
            "Sensor tolerance is below reliable floating-point precision for this range");
    }
    BigInteger b = BigInteger.valueOf(first.denominator()),
        d = BigInteger.valueOf(second.denominator());
    BigInteger common = b.divide(b.gcd(d)).multiply(d);
    BigInteger a = BigInteger.valueOf(first.numerator()).multiply(common.divide(b));
    BigInteger c = BigInteger.valueOf(second.numerator()).multiply(common.divide(d));
    period = common.doubleValue() / a.gcd(c).doubleValue();
  }

  public double repetitionPeriodRotations() {
    return period;
  }

  public boolean rangeIsUnique() {
    return max - min < period;
  }

  public Result resolve(double firstReading, double secondReading) {
    if (!MiscUtils.allFinite(firstReading, secondReading)) return invalid(Status.INVALID_INPUT, 0);
    double p = first.phase(firstReading), q = second.phase(secondReading);
    List<Interval> matches = new ArrayList<>();
    long begin = (long) Math.ceil(min * first.ratio() - p - first.toleranceRotations());
    long end = (long) Math.floor(max * first.ratio() - p + first.toleranceRotations());
    for (long k = begin; k <= end; k++) {
      double lo = Math.max(min, (p + k - first.toleranceRotations()) / first.ratio());
      double hi = Math.min(max, (p + k + first.toleranceRotations()) / first.ratio());
      long b = (long) Math.ceil(lo * second.ratio() - q - second.toleranceRotations() - 1e-12);
      long e = (long) Math.floor(hi * second.ratio() - q + second.toleranceRotations() + 1e-12);
      for (long j = b; j <= e; j++) {
        double lower = Math.max(lo, (q + j - second.toleranceRotations()) / second.ratio());
        double upper = Math.min(hi, (q + j + second.toleranceRotations()) / second.ratio());
        if (lower <= upper + positionEpsilon) {
          double low = Math.max(min, Math.min(max, Math.min(lower, upper)));
          double high = Math.max(low, Math.min(max, Math.max(lower, upper)));
          matches.add(new Interval(low, high));
        }
      }
    }
    matches.sort(Comparator.comparingDouble(Interval::low));
    List<Interval> merged = new ArrayList<>();
    for (Interval interval : matches) {
      if (!merged.isEmpty()
          && interval.low() <= merged.get(merged.size() - 1).high() + positionEpsilon) {
        Interval old = merged.remove(merged.size() - 1);
        merged.add(new Interval(old.low(), Math.max(old.high(), interval.high())));
      } else merged.add(interval);
    }
    if (merged.isEmpty()) return invalid(Status.INCONSISTENT, 0);
    if (merged.size() != 1) return invalid(Status.AMBIGUOUS, merged.size());
    Interval interval = merged.get(0);
    double position = (interval.low() + interval.high()) / 2;
    return new Result(
        Status.VALID,
        position,
        (interval.high() - interval.low()) / 2,
        phaseError(position, first, firstReading),
        phaseError(position, second, secondReading),
        1);
  }

  private static Result invalid(Status status, int count) {
    return new Result(status, Double.NaN, Double.NaN, Double.NaN, Double.NaN, count);
  }

  public static double wrap(double rotations) {
    return rotations - Math.floor(rotations);
  }

  private static double phaseError(double position, Encoder encoder, double reading) {
    double expected = encoder.direction() * position * encoder.ratio() + encoder.offsetRotations();
    return wrap(expected - reading + 0.5) - 0.5;
  }
}
