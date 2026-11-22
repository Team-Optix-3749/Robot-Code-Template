package frc.robot.auto;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Robot;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/** Logged selection with commands/exports prepared BEFORE enable. Never load paths in auto init. */
public final class AutoChooser {
  public enum Qualification {
    DRAFT,
    SIM_TESTED,
    HARDWARE_TESTED,
    COMPETITION_APPROVED
  }

  private static final class Entry {
    final Supplier<AutoRoutineCommand> factory;
    final Qualification qualification;
    AutoRoutineCommand prepared;
    boolean preparationFailed;

    Entry(Supplier<AutoRoutineCommand> factory, Qualification qualification) {
      this.factory = factory;
      this.qualification = qualification;
    }
  }

  private final LoggedDashboardChooser<String> chooser = new LoggedDashboardChooser<>("Autonomous");
  private final Map<String, Entry> routines = new LinkedHashMap<>();
  private Command active;

  public AutoChooser() {
    chooser.addDefaultOption("Do nothing", "Do nothing");
  }

  public boolean register(
      String name, Supplier<AutoRoutineCommand> factory, Qualification qualification) {
    if (DriverStation.isEnabled())
      throw new IllegalStateException("Register/preload routines before enable");
    if (routines.containsKey(name) || name.equals("Do nothing"))
      throw new IllegalArgumentException("Duplicate autonomous name");
    var entry = new Entry(factory, qualification);
    if (!prepare(name, entry)) return false;
    routines.put(name, entry);
    chooser.addOption(name + " [" + qualification + "]", name);
    return true;
  }

  private boolean prepare(String name, Entry entry) {
    try {
      var command = entry.factory.get();
      var errors = command.validationErrors();
      Logger.recordOutput("Auto/Validation/" + name, errors.toArray(String[]::new));
      if (!errors.isEmpty()) {
        entry.preparationFailed = true;
        return false;
      }
      entry.prepared = command;
      return true;
    } catch (RuntimeException ex) {
      entry.preparationFailed = true;
      Logger.recordOutput("Auto/Validation/" + name, new String[] {ex.toString()});
      return false;
    }
  }

  /** Rebuild only consumed routines, while disabled. A failed reload is not retried every 20 ms. */
  public void prepareWhileDisabled() {
    if (DriverStation.isEnabled()) return;
    for (var item : routines.entrySet())
      if (item.getValue().prepared == null && !item.getValue().preparationFailed) {
        if (!prepare(item.getKey(), item.getValue()))
          DriverStation.reportWarning("Auto preparation failed: " + item.getKey(), false);
      }
  }

  public void startSelected() {
    cancel();
    String selected = chooser.get();
    var entry = routines.get(selected);
    Logger.recordOutput("Auto/Selected", selected == null ? "Do nothing" : selected);
    try {
      if (entry == null)
        active =
            Commands.run(
                Robot::stopAll,
                Robot.actuators().toArray(edu.wpi.first.wpilibj2.command.Subsystem[]::new));
      else {
        Logger.recordOutput("Auto/Qualification", entry.qualification);
        if (entry.prepared == null)
          throw new IllegalStateException("Selected routine was not prepared while disabled");
        active = entry.prepared;
        entry.prepared = null;
      }
      edu.wpi.first.wpilibj2.command.CommandScheduler.getInstance().schedule(active);
    } catch (RuntimeException ex) {
      Robot.stopAll();
      DriverStation.reportError("Auto refused: " + ex, false);
    }
  }

  public void cancel() {
    if (active != null) {
      active.cancel();
      active = null;
    }
    Robot.stopAll();
  }
}
