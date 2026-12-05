package frc.robot.commands.actions;

import org.littletonrobotics.junction.Logger;
import org.wpilib.math.filter.Debouncer;

/** One teleop/auto policy. Falling readiness is immediate; rising readiness requires dwell. */
public final class ShotReadiness {
  public enum Reason {
    DISARMED,
    ROLLER_NOT_READY,
    ELEVATOR_NOT_READY,
    ARM_NOT_READY,
    STABILIZING,
    READY
  }

  private Debouncer dwell = new Debouncer(0.12, Debouncer.DebounceType.RISING);
  private boolean armed;
  private Reason reason = Reason.DISARMED;

  public void reset() {
    dwell = new Debouncer(0.12, Debouncer.DebounceType.RISING);
    armed = true;
    reason = Reason.STABILIZING;
  }

  public boolean update(boolean rollerReady, boolean elevatorReady, boolean armReady) {
    boolean allReady = armed && rollerReady && elevatorReady && armReady;
    boolean stable = dwell.calculate(allReady);
    if (!armed) {
      reason = Reason.DISARMED;
    } else if (!rollerReady) {
      reason = Reason.ROLLER_NOT_READY;
    } else if (!elevatorReady) {
      reason = Reason.ELEVATOR_NOT_READY;
    } else if (!armReady) {
      reason = Reason.ARM_NOT_READY;
    } else {
      reason = stable ? Reason.READY : Reason.STABILIZING;
    }
    Logger.recordOutput("Shooting/ReadinessReason", reason);
    return stable && allReady;
  }

  public Reason reason() {
    return reason;
  }
}
