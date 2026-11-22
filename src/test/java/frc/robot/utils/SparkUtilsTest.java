package frc.robot.utils;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;

class SparkUtilsTest {
  @Test
  void hardwareFaultIncludesSensorWarningNotOnlyFaultBits() {
    assertFalse(new SparkUtils.Status(0, 0, false, false, true).hardwareFault());
    assertTrue(new SparkUtils.Status(1, 0, false, false, true).hardwareFault());
    assertTrue(new SparkUtils.Status(0, 1, true, false, true).hardwareFault());
    var reset = new SparkUtils.Status(0, 1, false, true, true);
    assertTrue(reset.resetDetected());
    assertFalse(reset.hardwareFault(), "Reset is a distinct provenance/configuration issue");
  }
}
