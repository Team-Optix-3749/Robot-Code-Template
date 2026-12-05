package frc.robot.telemetry;

import com.revrobotics.util.StatusLogger;
import frc.robot.BuildConstants;
import frc.robot.config.RobotHardware;
import frc.robot.config.RuntimeConfig;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedPowerDistribution;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.hardware.power.PowerDistribution.ModuleType;

/** Process-wide logger service; start it once before constructing hardware or commands. */
public final class Telemetry {
  private Telemetry() {}

  private static boolean revLoggingStarted;

  public static void start(LoggedRobot robot, RuntimeConfig.Mode mode) {
    Logger.recordMetadata("ProjectName", "Optix FRC Template");
    Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
    Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
    Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);
    Logger.recordMetadata("GitDate", BuildConstants.GIT_DATE);
    Logger.recordMetadata("GitDirty", Integer.toString(BuildConstants.DIRTY));
    Logger.recordMetadata("RuntimeMode", mode.name());
    Logger.recordMetadata("ConfigurationStatus", "EXAMPLE / NOT HARDWARE QUALIFIED");
    switch (mode) {
      case REAL -> {
        Logger.addDataReceiver(new WPILOGWriter("/home/systemcore/logs"));
        Logger.addDataReceiver(new NT4Publisher());
        if (RobotHardware.DRIVE_ENABLED
            || RobotHardware.ROLLER_ENABLED
            || RobotHardware.FEEDER_ENABLED
            || RobotHardware.ELEVATOR_ENABLED
            || RobotHardware.ARM_ENABLED) {
          StatusLogger.start();
          revLoggingStarted = true;
        }
        if (RobotHardware.POWER_DISTRIBUTION_ENABLED)
          LoggedPowerDistribution.getInstance(
              RobotHardware.MECHANISM_CAN_PORT.value, RobotHardware.PDH_ID, ModuleType.REV);
      }
      case SIM -> {
        String directory = System.getProperty("logDirectory", "logs");
        createDirectory(Path.of(directory));
        Logger.addDataReceiver(new WPILOGWriter(directory));
        Logger.addDataReceiver(new NT4Publisher());
      }
      case REPLAY -> {
        robot.setUseTiming(false);
        String input = System.getProperty("replayLog", System.getenv("AKIT_LOG_PATH"));
        if (input == null || input.isBlank()) input = LogFileUtil.findReplayLog();
        if (!Files.isRegularFile(Path.of(input)))
          throw new IllegalArgumentException("Replay log not found: " + input);
        String output =
            System.getProperty("replayOutput", LogFileUtil.addPathSuffix(input, "_replay"));
        if (Path.of(input)
            .toAbsolutePath()
            .normalize()
            .equals(Path.of(output).toAbsolutePath().normalize()))
          throw new IllegalArgumentException("Replay output may not overwrite its input");
        createDirectory(Path.of(output).toAbsolutePath().getParent());
        Logger.setReplaySource(new WPILOGReader(input));
        Logger.addDataReceiver(new WPILOGWriter(output));
        Logger.addDataReceiver(new NT4Publisher());
      }
    }
    Logger.start();
  }

  public static void stopRevLogging() {
    if (revLoggingStarted) {
      StatusLogger.stop();
      revLoggingStarted = false;
    }
  }

  private static void createDirectory(Path path) {
    try {
      Files.createDirectories(path);
    } catch (IOException ex) {
      throw new IllegalStateException("Cannot create log directory " + path, ex);
    }
  }
}
