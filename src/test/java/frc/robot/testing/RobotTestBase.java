package frc.robot.testing;

import frc.robot.Robot;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

/** Real scheduler, deterministic 20ms time. Never call a subsystem periodic twice per tick. */
public abstract class RobotTestBase {
  protected final CommandScheduler scheduler = CommandScheduler.getInstance();
  private final List<AutoCloseable> resources = new ArrayList<>();

  @BeforeAll
  static void initializeHal() {
    if (!HAL.initialize()) throw new IllegalStateException("HAL initialization failed");
    DriverStationBackend.observeUserProgramStarting();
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
    DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    DriverStationSim.notifyNewData();
  }

  protected <T extends AutoCloseable> T track(T resource) {
    resources.add(resource);
    return resource;
  }

  protected void enableTeleop() {
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
  }

  protected void enableAuto(AllianceStationID alliance) {
    DriverStationSim.setAllianceStationId(alliance);
    DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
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
