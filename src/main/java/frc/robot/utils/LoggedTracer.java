package frc.robot.utils;

import org.littletonrobotics.junction.Logger;
import org.wpilib.system.Timer;

/** Reset at the beginning of each robotPeriodic, not just once during startup. */
public final class LoggedTracer {
  private static double previous;

  private LoggedTracer() {}

  public static void reset() {
    previous = Timer.getTimestamp();
  }

  public static void record(String epoch) {
    double now = Timer.getTimestamp();
    Logger.recordOutput("LoopTiming/" + epoch + "Ms", (now - previous) * 1000);
    previous = now;
  }
}
