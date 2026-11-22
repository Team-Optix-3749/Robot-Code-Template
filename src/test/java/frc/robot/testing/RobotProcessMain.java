package frc.robot.testing;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import frc.robot.Robot;
import frc.robot.subsystems.roller.Roller;
import java.util.concurrent.atomic.AtomicReference;

/**
 * Fresh process entry point: never reset/restart AdvantageKit's global Logger in a JUnit fixture.
 */
public final class RobotProcessMain {
  public static void main(String[] args) throws Exception {
    if (!HAL.initialize(500, 0)) throw new IllegalStateException("HAL initialization failed");
    if (args[0].equals("replay")) {
      System.setProperty("replay", "true");
      System.setProperty("replayLog", args[1]);
      System.setProperty("replayOutput", args[2]);
      // At EOF AdvantageKit closes the writer and exits this child JVM normally.
      try (var robot = new Robot()) {
        robot.startCompetition();
      }
      return;
    }
    System.setProperty("logDirectory", args[1]);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    DriverStationSim.setJoystickAxisCount(0, 6);
    DriverStationSim.setJoystickButtonCount(0, 10);
    DriverStationSim.setJoystickIsXbox(0, true);
    DriverStationSim.setJoystickName(0, "Test Xbox");
    DriverStationSim.notifyNewData();
    SimHooks.pauseTiming();
    AtomicReference<Throwable> failure = new AtomicReference<>();
    try (var robot = new Robot()) {
      Thread stimulus =
          new Thread(
              () -> {
                try {
                  SimHooks.waitForProgramStart();
                  ticks(10);
                  if (Robot.drive == null || !Robot.drive.isHealthy())
                    throw new AssertionError("Drive did not initialize");
                  DriverStationSim.setEnabled(true);
                  DriverStationSim.setAutonomous(false);
                  ticks(3);
                  DriverStationSim.setJoystickButton(0, 5, true);
                  ticks(10);
                  DriverStationSim.setJoystickButton(0, 5, false);
                  ticks(3);
                  DriverStationSim.setJoystickAxis(0, 3, 1);
                  ticks(250);
                  if (Robot.feeder.getControlMode() != Roller.ControlMode.VELOCITY)
                    throw new AssertionError("Recorded shot never became ready");
                  DriverStationSim.setJoystickAxis(0, 3, 0);
                  ticks(3);
                  DriverStationSim.setEnabled(false);
                  ticks(3);
                } catch (Throwable ex) {
                  failure.set(ex);
                } finally {
                  robot.endCompetition();
                }
              },
              "deterministic-stimulus");
      stimulus.setDaemon(true);
      stimulus.start();
      robot.startCompetition();
      stimulus.join(2000);
      if (failure.get() != null) throw new AssertionError("Robot recording failed", failure.get());
    } finally {
      SimHooks.resumeTiming();
    }
  }

  private static void ticks(int count) {
    for (int i = 0; i < count; i++) {
      DriverStationSim.notifyNewData();
      SimHooks.stepTiming(0.02);
    }
  }
}
