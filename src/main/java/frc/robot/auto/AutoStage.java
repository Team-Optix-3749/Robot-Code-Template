package frc.robot.auto;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.WrapperCommand;
import frc.robot.utils.MiscUtils;

/** A failed/timed-out stage blocks its sequence until the session cancels it; never advances. */
final class AutoStage extends WrapperCommand {
  private final AutoRunContext context;
  private final String label;
  private final double budget;
  private double start;
  private boolean initialized;

  AutoStage(AutoRunContext context, String label, double budget, Command child) {
    super(child);
    MiscUtils.requirePositive(budget, "Action deadline");
    this.context = context;
    this.label = label;
    this.budget = budget;
    setName(label);
  }

  @Override
  public void initialize() {
    initialized = false;
    start = Timer.getTimestamp();
    if (context.failed()) return;
    context.enterStep(label);
    initialized = true;
    try {
      super.initialize();
    } catch (RuntimeException ex) {
      context.fail(label + " initialization threw: " + ex);
    }
  }

  @Override
  public void execute() {
    if (context.failed() || !initialized) return;
    if (Timer.getTimestamp() - start >= budget) {
      context.fail(label + " exceeded " + budget + "s stage deadline");
      return;
    }
    try {
      super.execute();
    } catch (RuntimeException ex) {
      context.fail(label + " execution threw: " + ex);
    }
  }

  @Override
  public boolean isFinished() {
    // Critical: reporting success here would initialize the next command in a WPILib sequence.
    if (context.failed() || !initialized) return false;
    try {
      return super.isFinished();
    } catch (RuntimeException ex) {
      context.fail(label + " completion check threw: " + ex);
      return false;
    }
  }

  @Override
  public void end(boolean interrupted) {
    if (!initialized) return;
    initialized = false;
    try {
      super.end(interrupted || context.failed());
    } catch (RuntimeException ex) {
      context.fail(label + " cleanup threw: " + ex);
      throw ex; // Abort the enclosing WPILib sequence before it initializes another child.
    }
  }
}
