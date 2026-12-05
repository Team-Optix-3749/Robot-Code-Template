package frc.robot.testing;

import frc.robot.Robot;
import frc.robot.subsystems.roller.Roller;
import java.util.Arrays;
import java.util.concurrent.atomic.AtomicReference;
import java.util.concurrent.locks.LockSupport;
import org.wpilib.driverstation.XboxController;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

/**
 * Fresh process entry point that avoids resetting AdvantageKit's global Logger in a JUnit fixture.
 */
public final class RobotProcessMain {
  public static void main(String[] args) throws Exception {
    if (!HAL.initialize()) throw new IllegalStateException("HAL initialization failed");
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
    DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
    DriverStationSim.setJoystickAxesMaximumIndex(0, 6);
    DriverStationSim.setJoystickButtonsMaximumIndex(0, XboxController.Button.DPAD_RIGHT.value + 1);
    DriverStationSim.setJoystickIsGamepad(0, true);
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
                  assertDashboardChooser();
                  DriverStationSim.setEnabled(true);
                  DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
                  ticks(20);
                  DriverStationSim.setJoystickButton(
                      0, XboxController.Button.LEFT_BUMPER.value, true);
                  ticks(10);
                  DriverStationSim.setJoystickButton(
                      0, XboxController.Button.LEFT_BUMPER.value, false);
                  ticks(3);
                  DriverStationSim.setJoystickAxis(0, XboxController.Axis.RIGHT_TRIGGER.value, 1);
                  ticks(250);
                  if (Robot.feeder.getControlMode() != Roller.ControlMode.VELOCITY)
                    throw new AssertionError("Recorded shot never became ready");
                  DriverStationSim.setJoystickAxis(0, XboxController.Axis.RIGHT_TRIGGER.value, 0);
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

  private static void assertDashboardChooser() {
    var table = NetworkTableInstance.getDefault();
    try (var options = table.getStringArrayTopic("/Autonomous/options").subscribe(new String[0]);
        var defaultOption = table.getStringTopic("/Autonomous/default").subscribe("")) {
      var actualOptions = options.get();
      var actualDefault = defaultOption.get();
      var expectedOptions = new String[] {"Do nothing", "Example straight (SIM ONLY)"};
      if (!Arrays.equals(expectedOptions, actualOptions) || !actualDefault.equals("Do nothing")) {
        throw new AssertionError(
            "Unexpected autonomous dashboard: options="
                + Arrays.toString(actualOptions)
                + ", default="
                + actualDefault);
      }
    }
  }

  private static void ticks(int count) {
    for (int i = 0; i < count; i++) {
      DriverStationSim.notifyNewData();
      SimHooks.stepTiming(0.02);
      LockSupport.parkNanos(5_000_000);
    }
  }
}
