package frc.robot.utils;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;

class MiscUtilsTest {
  @Test
  void invalidVoltageFailsClosed() {
    assertEquals(0, MiscUtils.voltageClamp(Double.NaN));
    assertEquals(0, MiscUtils.voltageClamp(Double.POSITIVE_INFINITY));
    assertEquals(0, MiscUtils.voltageClamp(2, -1));
    assertEquals(6, MiscUtils.voltageClamp(8, 6));
    assertEquals(-12, MiscUtils.voltageClamp(-15));
  }

  @Test
  void directionalLimitsAllowRecoveryNotOutwardMotion() {
    assertEquals(0, MiscUtils.applyDirectionalLimits(-2, 0, 0, 1));
    assertEquals(2, MiscUtils.applyDirectionalLimits(2, 0, 0, 1));
    assertEquals(0, MiscUtils.applyDirectionalLimits(2, 1, 0, 1));
    assertEquals(-2, MiscUtils.applyDirectionalLimits(-2, 1, 0, 1));
    assertEquals(0, MiscUtils.applyDirectionalLimits(2, Double.NaN, 0, 1));
  }

  @Test
  void angularErrorsWrap() {
    assertEquals(
        Math.toRadians(2),
        MiscUtils.angleErrorRadians(Math.toRadians(-179), Math.toRadians(179)),
        1e-9);
  }

  @Test
  void atGoalRequiresLowMeasuredVelocityAndFiniteValues() {
    assertTrue(MiscUtils.atGoal(1, 1, 0, 0.01, 0.1));
    assertFalse(MiscUtils.atGoal(1, 1, 1, 0.01, 0.1));
    assertFalse(MiscUtils.atGoal(Double.NaN, 1, 0, 0.01, 0.1));
  }
}
