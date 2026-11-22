package frc.robot.testing;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.Robot;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;

/** Real scheduler, deterministic 20ms time. Never call a subsystem periodic twice per tick. */
public abstract class RobotTestBase {
  protected final CommandScheduler scheduler = CommandScheduler.getInstance();
  private final List<AutoCloseable> resources = new ArrayList<>();

  @BeforeAll
  static void initializeHal() {
    if (!HAL.initialize(500, 0)) throw new IllegalStateException("HAL initialization failed");
  }

  @BeforeEach
  void prepareRobot() {
    SimHooks.pauseTiming();
    scheduler.enable();
    scheduler.cancelAll();
    scheduler.unregisterAllSubsystems();
    scheduler.clearComposedCommands();
    scheduler.getActiveButtonLoop().clear();
    scheduler.getDefaultButtonLoop().clear();
    scheduler.setActiveButtonLoop(scheduler.getDefaultButtonLoop());
    clearGlobals();
    DriverStationSim.resetData();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
  }

  protected <T extends AutoCloseable> T track(T resource) {
    resources.add(resource);
    return resource;
  }

  protected void enableTeleop() {
    DriverStationSim.setAutonomous(false);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
  }

  protected void enableAuto(AllianceStationID alliance) {
    DriverStationSim.setAllianceStationId(alliance);
    DriverStationSim.setAutonomous(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
  }

  protected void disable() {
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
  }

  protected void tick() {
    tick(1);
  }

  protected void tick(int count) {
    for (int i = 0; i < count; i++) {
      SimHooks.stepTiming(0.02);
      DriverStationSim.notifyNewData();
      scheduler.run();
    }
  }

  @AfterEach
  void cleanRobot() throws Exception {
    try {
      scheduler.cancelAll();
      scheduler.getActiveButtonLoop().clear();
      scheduler.getDefaultButtonLoop().clear();
      scheduler.setActiveButtonLoop(scheduler.getDefaultButtonLoop());
      scheduler.unregisterAllSubsystems();
      scheduler.clearComposedCommands();
      for (int i = resources.size() - 1; i >= 0; i--) resources.get(i).close();
    } finally {
      resources.clear();
      clearGlobals();
      DriverStationSim.resetData();
      DriverStationSim.notifyNewData();
      SimHooks.resumeTiming();
    }
  }

  private static void clearGlobals() {
    Robot.drive = null;
    Robot.roller = null;
    Robot.feeder = null;
    Robot.elevator = null;
    Robot.arm = null;
    Robot.vision = null;
    Robot.navigation = null;
  }
}
