package frc.robot.commands.actions;

import frc.robot.Robot;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.elevator.Elevator;
import org.wpilib.command2.StartEndCommand;

/** Moves the arm and elevator to their stow goals together and holds them while scheduled. */
public final class Stow extends StartEndCommand {
  public Stow() {
    super(
        () -> {
          Robot.elevator.requestGoal(Elevator.Goal.STOW);
          Robot.arm.requestGoal(Arm.Goal.STOW);
        },
        () -> {
          Robot.elevator.stop();
          Robot.arm.stop();
        },
        Robot.elevator,
        Robot.arm);
  }
}
