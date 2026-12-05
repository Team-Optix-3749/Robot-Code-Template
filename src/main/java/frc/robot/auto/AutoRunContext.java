package frc.robot.auto;

import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.MatchState;
import org.wpilib.system.Timer;

/** Per-run state. A failed action cannot silently advance to another action. */
public final class AutoRunContext {
  public enum Result {
    IDLE,
    RUNNING,
    SUCCEEDED,
    FAILED,
    TIMED_OUT,
    INTERRUPTED
  }

  public static final double MAX_SECONDS = frc.robot.config.AutoDriveConfig.MAX_PLANNED_DURATION_S;
  private final String name;
  private final Timer timer = new Timer();
  private Result result = Result.IDLE;
  private String failure = "";
  private String step = "";
  private boolean flipped;

  public AutoRunContext(String name) {
    this.name = name;
  }

  void begin() {
    result = Result.RUNNING;
    failure = "";
    step = "Preparing";
    timer.restart();
    var alliance = MatchState.getAlliance();
    flipped = alliance.orElse(Alliance.BLUE) == Alliance.RED;
    if (alliance.isEmpty()) fail("Alliance is unknown; refusing to guess a field side");
    log();
  }

  public void enterStep(String step) {
    this.step = step;
    log();
  }

  public void fail(String reason) {
    if (!failure.isEmpty()) return;
    failure = reason;
    result = Result.FAILED;
    DriverStationErrors.reportWarning("Auto " + name + ": " + reason, false);
    log();
  }

  void timeout() {
    if (failed()) return;
    fail("Autonomous time budget exhausted");
    result = Result.TIMED_OUT;
    log();
  }

  void finish(boolean interrupted) {
    timer.stop();
    if (!failed()) result = interrupted ? Result.INTERRUPTED : Result.SUCCEEDED;
    log();
  }

  public boolean failed() {
    return !failure.isEmpty();
  }

  public boolean flipped() {
    return flipped;
  }

  public String failure() {
    return failure;
  }

  public String step() {
    return step;
  }

  public Result result() {
    return result;
  }

  public double elapsedSeconds() {
    return timer.get();
  }

  public double remainingSeconds() {
    return Math.max(0, MAX_SECONDS - timer.get());
  }

  void log() {
    Logger.recordOutput("Auto/Name", name);
    Logger.recordOutput("Auto/Step", step);
    Logger.recordOutput("Auto/Result", result.toString());
    Logger.recordOutput("Auto/Fault", failure);
    Logger.recordOutput("Auto/ElapsedSeconds", timer.get());
    Logger.recordOutput("Auto/FlippedForRed", flipped);
  }
}
