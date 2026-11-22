package frc.robot.commands;

import edu.wpi.first.math.filter.Debouncer;
import org.littletonrobotics.junction.Logger;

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

  private Debouncer dwell = new Debouncer(0.12, Debouncer.DebounceType.kRising);
  private boolean armed;
  private Reason reason = Reason.DISARMED;

  public void reset() {
    dwell = new Debouncer(0.12, Debouncer.DebounceType.kRising);
    armed = true;
    reason = Reason.STABILIZING;
  }

  public boolean update(boolean rollerReady, boolean elevatorReady, boolean armReady) {
    boolean allReady = armed && rollerReady && elevatorReady && armReady;
    boolean stable = dwell.calculate(allReady);
    reason =
        !armed
            ? Reason.DISARMED
            : !rollerReady
                ? Reason.ROLLER_NOT_READY
                : !elevatorReady
                    ? Reason.ELEVATOR_NOT_READY
                    : !armReady ? Reason.ARM_NOT_READY : stable ? Reason.READY : Reason.STABILIZING;
    Logger.recordOutput("Shooting/ReadinessReason", reason);
    return stable && allReady;
  }

  public Reason reason() {
    return reason;
  }
}
