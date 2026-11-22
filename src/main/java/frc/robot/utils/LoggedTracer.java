package frc.robot.utils;

import edu.wpi.first.wpilibj.Timer;
import org.littletonrobotics.junction.Logger;

/** Reset at the beginning of each robotPeriodic, not just once during startup. */
public final class LoggedTracer {
  private static double previous;

  private LoggedTracer() {}

  public static void reset() {
    previous = Timer.getFPGATimestamp();
  }

  public static void record(String epoch) {
    double now = Timer.getFPGATimestamp();
    Logger.recordOutput("LoopTiming/" + epoch + "Ms", (now - previous) * 1000);
    previous = now;
  }
}
