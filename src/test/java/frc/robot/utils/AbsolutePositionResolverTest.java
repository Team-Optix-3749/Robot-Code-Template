package frc.robot.utils;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.utils.AbsolutePositionResolver.Encoder;
import frc.robot.utils.AbsolutePositionResolver.Status;
import org.junit.jupiter.api.Test;

class AbsolutePositionResolverTest {
  private static Encoder encoder(long numerator, long denominator) {
    return new Encoder(numerator, denominator, 1, 0, 0.001);
  }

  private static double reading(Encoder sensor, double position) {
    return AbsolutePositionResolver.wrap(
        sensor.direction() * position * sensor.ratio() + sensor.offsetRotations());
  }

  @Test
  void rationalGearingPeriodIsNotProductOfRatios() {
    assertEquals(
        10,
        new AbsolutePositionResolver(encoder(1, 1), encoder(9, 10), 0, 9.9)
            .repetitionPeriodRotations());
    var harmonic = new AbsolutePositionResolver(encoder(1, 1), encoder(2, 1), 0, 2);
    assertEquals(1, harmonic.repetitionPeriodRotations());
    assertFalse(harmonic.rangeIsUnique());
  }

  @Test
  void reconstructsAcrossTravelIncludingNegativeAndWrapBoundaries() {
    var a = encoder(1, 1);
    var b = encoder(9, 10);
    var resolver = new AbsolutePositionResolver(a, b, -4.9, 4.9);
    for (double position : new double[] {-4.899, -3.2, -1, -0.0001, 0, 0.0001, 1, 2.735, 4.899}) {
      var result = resolver.resolve(reading(a, position), reading(b, position));
      assertEquals(Status.VALID, result.status(), "position=" + position);
      assertEquals(position, result.positionRotations(), 0.002);
    }
  }

  @Test
  void offsetAndDirectionAreIndependentOfGearing() {
    var a = new Encoder(4, 3, -1, 0.27, 0.001);
    var b = new Encoder(7, 5, 1, -0.19, 0.001);
    var resolver = new AbsolutePositionResolver(a, b, -2, 2);
    var result = resolver.resolve(reading(a, 1.23), reading(b, 1.23));
    assertTrue(result.valid());
    assertEquals(1.23, result.positionRotations(), 0.002);
  }

  @Test
  void acceptsSmallNoiseOnEitherSideOfZero() {
    var a = encoder(1, 1);
    var b = encoder(9, 10);
    var resolver = new AbsolutePositionResolver(a, b, -1, 8.9);
    var result = resolver.resolve(0.9997, 0.0003);
    assertEquals(Status.VALID, result.status());
    assertEquals(0, result.positionRotations(), 0.001);
    assertTrue(Math.abs(result.firstErrorRotations()) <= a.toleranceRotations() + 1e-12);
    assertTrue(Math.abs(result.secondErrorRotations()) <= b.toleranceRotations() + 1e-12);
  }

  @Test
  void reportsRepeatedSolutionsRatherThanChoosingNearestZero() {
    var resolver = new AbsolutePositionResolver(encoder(1, 1), encoder(9, 10), 0, 21);
    var result = resolver.resolve(0.2, 0.18);
    assertEquals(Status.AMBIGUOUS, result.status());
    assertEquals(3, result.candidates());
    assertTrue(Double.isNaN(result.positionRotations()));
  }

  @Test
  void noisyAdjacentSolutionsCanAlsoBeAmbiguousInsideOnePeriod() {
    var a = new Encoder(1, 1, 1, 0, 0.06);
    var b = new Encoder(99, 100, 1, 0, 0.06);
    var result = new AbsolutePositionResolver(a, b, 0, 5).resolve(0.2, 0.198);
    assertEquals(Status.AMBIGUOUS, result.status());
  }

  @Test
  void inconsistentMeasurementsDoNotReturnZero() {
    var result =
        new AbsolutePositionResolver(encoder(1, 1), encoder(2, 1), 0, 0.9).resolve(0.1, 0.7);
    assertEquals(Status.INCONSISTENT, result.status());
    assertTrue(Double.isNaN(result.positionRotations()));
  }

  @Test
  void excludesPositionsOutsideAllowedTravel() {
    var result =
        new AbsolutePositionResolver(encoder(1, 1), encoder(9, 10), 1, 2).resolve(0.3, 0.27);
    assertEquals(Status.INCONSISTENT, result.status());
  }

  @Test
  void invalidReadingsFailExplicitly() {
    var resolver = new AbsolutePositionResolver(encoder(1, 1), encoder(9, 10), 0, 9.9);
    assertEquals(Status.INVALID_INPUT, resolver.resolve(Double.NaN, 0).status());
    assertEquals(Status.INVALID_INPUT, resolver.resolve(0, Double.POSITIVE_INFINITY).status());
  }

  @Test
  void noiseSweepAlwaysContainsTheTruePositionWithinReportedUncertainty() {
    var a = encoder(1, 1);
    var b = encoder(9, 10);
    var resolver = new AbsolutePositionResolver(a, b, -4.9, 4.9);
    var random = new java.util.Random(3749);
    for (int i = 0; i < 1000; i++) {
      double position = -4.9 + random.nextDouble() * 9.8;
      var result =
          resolver.resolve(
              reading(a, position) + (random.nextDouble() - 0.5) * 0.0016,
              reading(b, position) + (random.nextDouble() - 0.5) * 0.0016);
      assertTrue(result.valid(), result.toString());
      assertTrue(
          Math.abs(position - result.positionRotations()) <= result.uncertaintyRotations() + 1e-12);
      assertTrue(Math.abs(result.firstErrorRotations()) <= a.toleranceRotations() + 1e-12);
      assertTrue(Math.abs(result.secondErrorRotations()) <= b.toleranceRotations() + 1e-12);
    }
  }

  @Test
  void veryHighGearingDoesNotMergeDistinctMechanicalCandidatesUsingAFixedEpsilon() {
    var resolver =
        new AbsolutePositionResolver(
            encoder(1_000_000_000_000L, 1), encoder(2_000_000_000_000L, 1), 0, 1e-10);
    assertEquals(Status.AMBIGUOUS, resolver.resolve(0.2, 0.4).status());
  }

  @Test
  void invalidConfigurationFailsAtConstruction() {
    assertThrows(IllegalArgumentException.class, () -> new Encoder(0, 1, 1, 0, 0.01));
    assertThrows(
        IllegalArgumentException.class,
        () -> new AbsolutePositionResolver(new Encoder(1, 1, 1, 0, 1e-100), encoder(1, 1), 0, 1));
    assertThrows(IllegalArgumentException.class, () -> new Encoder(1, 0, 1, 0, 0.01));
    assertThrows(IllegalArgumentException.class, () -> new Encoder(1, 1, 0, 0, 0.01));
    assertThrows(IllegalArgumentException.class, () -> new Encoder(1, 1, 1, 0, 0.5));
    assertThrows(
        IllegalArgumentException.class,
        () -> new AbsolutePositionResolver(encoder(1, 1), encoder(9, 10), 1, 0));
    assertThrows(
        IllegalArgumentException.class,
        () -> new AbsolutePositionResolver(encoder(10001, 1), encoder(1, 1), 0, 2));
  }
}
