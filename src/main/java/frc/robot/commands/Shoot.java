package frc.robot.commands;

import static edu.wpi.first.units.Units.RadiansPerSecond;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Robot;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.elevator.Elevator;
import java.util.function.Consumer;
import org.littletonrobotics.junction.Logger;

/**
 * Game-neutral example: roller + feeder + positioned arm/elevator. Replace goals and add targeting
 * prerequisites for the actual game. A timeout is failure, never permission to feed.
 */
public final class Shoot extends Command {
  private final ShotReadiness readiness = new ShotReadiness();
  private final double feedSeconds;
  private final Consumer<String> fail;
  private double start, last, readyFeedTime;
  private boolean failed, feedingLastCycle;

  /** Teleop: feed while held, with a bounded initial spool-up. */
  public Shoot() {
    this(Double.POSITIVE_INFINITY, reason -> {});
  }

  /**
   * Auto: count only ready feeding time; the enclosing auto action enforces its explicit deadline.
   */
  public Shoot(double feedSeconds, Consumer<String> fail) {
    if (!(feedSeconds > 0) || Double.isNaN(feedSeconds))
      throw new IllegalArgumentException("Invalid feed duration");
    this.feedSeconds = feedSeconds;
    this.fail = fail;
    addRequirements(Robot.roller, Robot.feeder, Robot.elevator, Robot.arm);
  }

  @Override
  public void initialize() {
    start = last = Timer.getTimestamp();
    readyFeedTime = 0;
    failed = feedingLastCycle = false;
    readiness.reset();
    Robot.feeder.stop();
    Logger.recordOutput("Shooting/Fault", "");
    boolean roller = Robot.roller.requestVelocity(RadiansPerSecond.of(180));
    boolean elevator = Robot.elevator.requestGoal(Elevator.Goal.LOW);
    boolean arm = Robot.arm.requestGoal(Arm.Goal.HIGH);
    if (!roller || !elevator || !arm) fault("Shot setup rejected: reference/feedback/goal");
  }

  @Override
  public void execute() {
    if (failed) return;
    double now = Timer.getTimestamp();
    double dt = Math.min(0.1, Math.max(0, now - last));
    last = now;
    if (feedingLastCycle) readyFeedTime += dt;
    if (!Robot.roller.isHealthy()
        || !Robot.feeder.isHealthy()
        || !Robot.elevator.isHealthy()
        || !Robot.arm.isHealthy()) {
      fault("Shot feedback unavailable");
      return;
    }
    boolean ready =
        readiness.update(Robot.roller.atGoal(), Robot.elevator.atGoal(), Robot.arm.atGoal());
    if (ready) {
      Robot.feeder.requestVelocity(RadiansPerSecond.of(100));
    } else Robot.feeder.stop();
    feedingLastCycle = ready;
    if (readyFeedTime == 0 && now - start >= 4) fault("Shot readiness timed out");
    Logger.recordOutput("Shooting/ReadyFeedSeconds", readyFeedTime);
    Logger.recordOutput("Shooting/ForceFeed", false);
  }

  private void fault(String reason) {
    failed = true;
    Robot.feeder.stop();
    fail.accept(reason);
    Logger.recordOutput("Shooting/Fault", reason);
  }

  @Override
  public boolean isFinished() {
    return failed || readyFeedTime >= feedSeconds;
  }

  @Override
  public void end(boolean interrupted) {
    feedingLastCycle = false;
    Robot.feeder.stop();
    Robot.roller.stop();
    Robot.elevator.stop();
    Robot.arm.stop();
  }
}
