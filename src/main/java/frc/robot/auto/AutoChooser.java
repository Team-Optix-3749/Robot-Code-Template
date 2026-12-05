package frc.robot.auto;

import frc.robot.Robot;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkChooser;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.Subsystem;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.RobotState;

/** Logged selection with commands/exports prepared BEFORE enable. Never load paths in auto init. */
public final class AutoChooser {
  private static final class Entry {
    final Supplier<AutoRoutineCommand> factory;
    AutoRoutineCommand prepared;
    boolean preparationFailed;

    Entry(Supplier<AutoRoutineCommand> factory) {
      this.factory = factory;
    }
  }

  private final LoggedNetworkChooser<String> chooser = new LoggedNetworkChooser<>("Autonomous");
  private final Map<String, Entry> routines = new LinkedHashMap<>();
  private Command active;

  public AutoChooser() {
    chooser.addDefault("Do nothing", "Do nothing");
  }

  public boolean register(String name, Supplier<AutoRoutineCommand> factory) {
    if (RobotState.isEnabled())
      throw new IllegalStateException("Register/preload routines before enable");
    if (routines.containsKey(name) || name.equals("Do nothing"))
      throw new IllegalArgumentException("Duplicate autonomous name");
    var entry = new Entry(factory);
    if (!prepare(name, entry)) return false;
    routines.put(name, entry);
    chooser.add(name, name);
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
    if (RobotState.isEnabled()) return;
    for (var item : routines.entrySet())
      if (item.getValue().prepared == null && !item.getValue().preparationFailed) {
        if (!prepare(item.getKey(), item.getValue()))
          DriverStationErrors.reportWarning("Auto preparation failed: " + item.getKey(), false);
      }
  }

  public void startSelected() {
    cancel();
    String selected = chooser.get();
    var entry = routines.get(selected);
    Logger.recordOutput("Auto/Selected", selected == null ? "Do nothing" : selected);
    try {
      if (entry == null)
        active = Commands.run(Robot::stopAll, Robot.actuators().toArray(Subsystem[]::new));
      else {
        if (entry.prepared == null)
          throw new IllegalStateException("Selected routine was not prepared while disabled");
        active = entry.prepared;
        entry.prepared = null;
      }
      CommandScheduler.getInstance().schedule(active);
    } catch (RuntimeException ex) {
      Robot.stopAll();
      DriverStationErrors.reportError("Auto refused: " + ex, false);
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
