package frc.robot.utils;

import java.math.BigInteger;
import java.util.Optional;

/** Exact generalized CRT. A solution denotes x = remainder (mod modulus), modulus > 0. */
public final class ChineseRemainder {
  private ChineseRemainder() {}

  public record Congruence(BigInteger remainder, BigInteger modulus) {
    public Congruence {
      if (remainder == null || modulus == null || modulus.signum() <= 0)
        throw new IllegalArgumentException("CRT requires a remainder and positive modulus");
      remainder = remainder.mod(modulus);
    }

    public Congruence(long remainder, long modulus) {
      this(BigInteger.valueOf(remainder), BigInteger.valueOf(modulus));
    }
  }

  /** Empty means inconsistent equations, not an assumed zero. Noncoprime moduli are supported. */
  public static Optional<Congruence> solve(Congruence first, Congruence second) {
    BigInteger m = first.modulus(), n = second.modulus();
    BigInteger gcd = m.gcd(n);
    BigInteger difference = second.remainder().subtract(first.remainder());
    if (!difference.mod(gcd).equals(BigInteger.ZERO)) return Optional.empty();
    BigInteger reducedN = n.divide(gcd);
    BigInteger multiplier =
        reducedN.equals(BigInteger.ONE)
            ? BigInteger.ZERO
            : difference.divide(gcd).multiply(m.divide(gcd).modInverse(reducedN)).mod(reducedN);
    BigInteger period = m.multiply(reducedN);
    return Optional.of(new Congruence(first.remainder().add(m.multiply(multiplier)), period));
  }
}
