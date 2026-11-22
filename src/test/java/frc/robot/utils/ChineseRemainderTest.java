package frc.robot.utils;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.utils.ChineseRemainder.Congruence;
import java.math.BigInteger;
import org.junit.jupiter.api.Test;

class ChineseRemainderTest {
  @Test
  void coprime() {
    var result = ChineseRemainder.solve(new Congruence(2, 3), new Congruence(3, 5)).orElseThrow();
    assertEquals(BigInteger.valueOf(8), result.remainder());
    assertEquals(BigInteger.valueOf(15), result.modulus());
  }

  @Test
  void consistentNoncoprime() {
    var result = ChineseRemainder.solve(new Congruence(2, 6), new Congruence(8, 9)).orElseThrow();
    assertEquals(BigInteger.valueOf(8), result.remainder());
    assertEquals(BigInteger.valueOf(18), result.modulus());
  }

  @Test
  void inconsistentNoncoprime() {
    assertTrue(ChineseRemainder.solve(new Congruence(1, 4), new Congruence(2, 6)).isEmpty());
  }

  @Test
  void normalizesNegativeAndSupportsDivisibleModuli() {
    assertEquals(
        BigInteger.valueOf(5),
        ChineseRemainder.solve(new Congruence(-1, 6), new Congruence(2, 3))
            .orElseThrow()
            .remainder());
  }

  @Test
  void doesNotOverflowLong() {
    var a = new Congruence(5, 4_000_000_007L);
    var b = new Congruence(5, 4_000_000_009L);
    var solution = ChineseRemainder.solve(a, b).orElseThrow();
    assertEquals(BigInteger.valueOf(5), solution.remainder());
    assertTrue(solution.modulus().compareTo(BigInteger.valueOf(Long.MAX_VALUE)) > 0);
  }

  @Test
  void rejectsInvalidModuli() {
    assertThrows(IllegalArgumentException.class, () -> new Congruence(0, 0));
  }
}
