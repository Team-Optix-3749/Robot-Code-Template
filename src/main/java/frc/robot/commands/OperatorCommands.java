package frc.robot.commands;

import static org.wpilib.units.Units.RadiansPerSecond;

import frc.robot.Robot;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;

/** Operator commands only: never construct a static command before Robot.* has been assigned. */
public final class OperatorCommands {
  private OperatorCommands() {}

  public static Command forceFeed() {
    return Commands.startEnd(
            () -> {
              Logger.recordOutput("Shooting/ForceFeed", true);
              Robot.feeder.requestVelocity(RadiansPerSecond.of(100));
            },
            () -> {
              Robot.feeder.stop();
              Logger.recordOutput("Shooting/ForceFeed", false);
            },
            Robot.feeder)
        .withName("FORCE FEED (bypasses readiness, not output safety)");
  }

  public static Command stopAll() {
    return Commands.runOnce(
        Robot::stopAll, Robot.actuators().toArray(org.wpilib.command2.Subsystem[]::new));
  }
}
