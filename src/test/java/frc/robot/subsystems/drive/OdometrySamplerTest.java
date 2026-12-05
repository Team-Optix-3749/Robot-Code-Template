package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.*;

import java.util.Arrays;
import org.junit.jupiter.api.Test;

class OdometrySamplerTest {
  private static final double STEP = 0.001;

  private static final class SourceModule implements ModuleIO {
    double drive;
    double turn;
    long driveToken;
    long turnToken;
    boolean valid = true;

    SourceModule(int index, double drive, double turn) {
      this.drive = drive;
      this.turn = turn;
      driveToken = index + 1;
      turnToken = index + 5;
    }

    @Override
    public boolean readOdometry(double[] row, int offset, long[] timestamps, int timestampOffset) {
      row[offset] = drive;
      row[offset + 1] = turn;
      timestamps[timestampOffset] = driveToken;
      timestamps[timestampOffset + 1] = turnToken;
      return valid;
    }
  }

  private static final class SourceGyro implements GyroIO {
    double yaw = 0.3;
    long token = 100;
    boolean valid = true;

    @Override
    public boolean readOdometry(double[] row, int offset, long[] timestamps, int timestampOffset) {
      row[offset] = yaw;
      timestamps[timestampOffset] = token;
      return valid;
    }
  }

  private static final class Clock {
    double time = 1;

    double get() {
      double value = time;
      time += STEP;
      return value;
    }
  }

  private static void advance(SourceGyro gyro, SourceModule[] modules, int tick) {
    gyro.token += 100;
    for (int i = 0; i < 4; i++) {
      modules[i].driveToken += 100 + i;
      modules[i].turnToken += 200 + i;
    }
    modules[0].drive += 0.1 * tick;
  }

  private static double[] row(OdometrySampler.OdometryInputs inputs, int index) {
    return Arrays.copyOfRange(
        inputs.samples,
        index * OdometrySampler.ROW_LENGTH,
        (index + 1) * OdometrySampler.ROW_LENGTH);
  }

  @Test
  void invalidOrRepeatedSourcesProduceNoPartialRow() {
    var clock = new Clock();
    var gyro = new SourceGyro();
    var modules = new SourceModule[4];
    for (int i = 0; i < 4; i++) modules[i] = new SourceModule(i, i + 1, i + 0.5);
    var sampler = new OdometrySampler(gyro, modules, clock::get);

    gyro.valid = false;
    advance(gyro, modules, 1);
    assertFalse(sampler.sample());
    assertEquals(0, sampler.count());

    gyro.valid = true;
    modules[2].valid = false;
    assertFalse(sampler.sample());
    assertEquals(0, sampler.count());

    modules[2].valid = true;
    assertTrue(sampler.sample());
    assertEquals(1, sampler.count());

    // Repeating one accepted token rejects the whole next row.
    long repeated = modules[1].turnToken;
    advance(gyro, modules, 2);
    modules[1].turnToken = repeated;
    assertFalse(sampler.sample());
    assertEquals(1, sampler.count());

    advance(gyro, modules, 3);
    assertTrue(sampler.sample());
    assertEquals(2, sampler.count());
  }

  @Test
  void drainThroughLeavesLaterRowsPending() {
    var clock = new Clock();
    var gyro = new SourceGyro();
    var modules = new SourceModule[4];
    for (int i = 0; i < 4; i++) modules[i] = new SourceModule(i, i + 1, i + 0.5);
    var sampler = new OdometrySampler(gyro, modules, clock::get);

    assertTrue(sampler.sample());
    double firstCutoff = clock.time;
    advance(gyro, modules, 1);
    assertTrue(sampler.sample());

    var first = new OdometrySampler.OdometryInputs();
    sampler.drainThrough(firstCutoff, first);
    assertEquals(1, first.count);
    assertEquals(0.3, first.samples[1]);
    assertEquals(1.0, first.samples[2]);

    var pending = new OdometrySampler.OdometryInputs();
    sampler.drainThrough(Double.POSITIVE_INFINITY, pending);
    assertEquals(1, pending.count);
    assertEquals(1.1, pending.samples[2]);
  }

  @Test
  void overflowDropsOldestWholeRow() {
    var clock = new Clock();
    var gyro = new SourceGyro();
    var modules = new SourceModule[4];
    for (int i = 0; i < 4; i++) modules[i] = new SourceModule(i, i + 1, i + 0.5);
    var sampler = new OdometrySampler(gyro, modules, clock::get);

    double[] expectedFirst = null;
    double[] expectedLast = null;
    for (int i = 0; i < 33; i++) {
      if (i > 0) advance(gyro, modules, i);
      double expectedTimestamp = clock.time + STEP / 2;
      assertTrue(sampler.sample());
      double[] expected = {
        expectedTimestamp,
        gyro.yaw,
        modules[0].drive,
        modules[0].turn,
        modules[1].drive,
        modules[1].turn,
        modules[2].drive,
        modules[2].turn,
        modules[3].drive,
        modules[3].turn
      };
      if (i == 1) expectedFirst = expected;
      if (i == 32) expectedLast = expected;
    }
    assertEquals(32, sampler.count());
    assertEquals(1, sampler.droppedSamples());

    var inputs = new OdometrySampler.OdometryInputs();
    sampler.drainThrough(Double.POSITIVE_INFINITY, inputs);
    assertEquals(32, inputs.count);
    assertArrayEquals(expectedFirst, row(inputs, 0), 1e-9);
    assertArrayEquals(expectedLast, row(inputs, 31), 1e-9);
    assertEquals(1, inputs.droppedSamples);
  }
}
