package frc.robot.config;

import edu.wpi.first.wpilibj.RobotBase;

/** Execution mode is independent of hardware configuration. Replay uses real-robot gains. */
public final class RuntimeConfig {
  public enum Mode {
    REAL,
    SIM,
    REPLAY
  }

  public static final double LOOP_SECONDS = 0.02;
  public static final boolean TUNING_ENABLED = false;

  private RuntimeConfig() {}

  public static Mode mode() {
    if (RobotBase.isReal()) return Mode.REAL;
    return Boolean.getBoolean("replay") || "true".equalsIgnoreCase(System.getenv("REPLAY"))
        ? Mode.REPLAY
        : Mode.SIM;
  }
}
