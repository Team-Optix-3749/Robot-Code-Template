package frc.robot.commands;

import static edu.wpi.first.units.Units.RadiansPerSecond;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Robot;
import org.littletonrobotics.junction.Logger;

/** Factories only: never construct a static command before Robot.* has been assigned. */
public final class ExampleActions {
  private ExampleActions() {}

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
        Robot::stopAll, Robot.actuators().toArray(edu.wpi.first.wpilibj2.command.Subsystem[]::new));
  }
}
