package frc.robot.testing;

import frc.robot.Robot;
import frc.robot.auto.Navigation;
import frc.robot.commands.drive.DriveToPose;
import frc.robot.config.RuntimeConfig;
import frc.robot.subsystems.drive.Drive;
import frc.robot.telemetry.Telemetry;
import java.util.concurrent.atomic.AtomicReference;
import java.util.concurrent.locks.LockSupport;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

/** Fresh JVM with the REAL asynchronous LocalADStar in record, and no planner at all in replay. */
public final class NavigationProcessMain {
  private static final class NavigationRobot extends LoggedRobot {
    private final RuntimeConfig.Mode mode;
    private Navigation navigation;
    private DriveToPose command;
    private final AtomicReference<DriveToPose.Result> result =
        new AtomicReference<>(DriveToPose.Result.IDLE);

    NavigationRobot() {
      mode = RuntimeConfig.mode();
      Telemetry.start(this, mode);
      Robot.drive = new Drive(mode);
      navigation = new Navigation(mode);
    }

    @Override
    public void autonomousInit() {
      if (!Robot.drive.resetPose(new Pose2d(1, 1, new Rotation2d())))
        throw new AssertionError("Cannot seed test start pose");
      command = navigation.driveToPose(new Pose2d(3, 2, Rotation2d.fromDegrees(90)));
      CommandScheduler.getInstance().schedule(command);
    }

    @Override
    public void robotPeriodic() {
      CommandScheduler.getInstance().run();
      if (command != null) result.set(command.result());
    }

    @Override
    public void disabledInit() {
      if (command != null) command.cancel();
      if (Robot.drive != null) Robot.drive.stopModules();
    }

    @Override
    public void close() {
      CommandScheduler.getInstance().cancelAll();
      if (Robot.drive != null) Robot.drive.close();
      Logger.end();
      super.close();
    }
  }

  public static void main(String[] args) throws Exception {
    if (!HAL.initialize()) throw new IllegalStateException("HAL initialization failed");
    if (args[0].equals("replay")) {
      System.setProperty("replay", "true");
      System.setProperty("replayLog", args[1]);
      System.setProperty("replayOutput", args[2]);
      try (var robot = new NavigationRobot()) {
        robot.startCompetition();
      }
      return;
    }
    System.setProperty("logDirectory", args[1]);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
    DriverStationSim.notifyNewData();
    SimHooks.pauseTiming();
    var failure = new AtomicReference<Throwable>();
    try (var robot = new NavigationRobot()) {
      var stimulus =
          new Thread(
              () -> {
                try {
                  SimHooks.waitForProgramStart();
                  ticks(10);
                  DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
                  DriverStationSim.setEnabled(true);
                  ticks(650);
                  if (robot.result.get() != DriveToPose.Result.SUCCEEDED)
                    throw new AssertionError("Native navigation failed: " + robot.result.get());
                  DriverStationSim.setEnabled(false);
                  ticks(5);
                } catch (Throwable ex) {
                  failure.set(ex);
                } finally {
                  robot.endCompetition();
                }
              },
              "navigation-stimulus");
      stimulus.setDaemon(true);
      stimulus.start();
      robot.startCompetition();
      stimulus.join(2000);
      if (failure.get() != null)
        throw new AssertionError("Navigation recording failed", failure.get());
    } finally {
      SimHooks.resumeTiming();
    }
  }

  private static void ticks(int count) {
    for (int i = 0; i < count; i++) {
      DriverStationSim.notifyNewData();
      SimHooks.stepTiming(0.02);
      // OS scheduling allowance for the asynchronous planner, NOT the source of robot model time.
      LockSupport.parkNanos(1_000_000);
    }
  }
}
