package frc.robot.config;

import frc.robot.Robot;
import frc.robot.commands.OperatorCommands;
import frc.robot.commands.actions.Shoot;
import frc.robot.commands.actions.Stow;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.util.MathUtil;

/** Owns the controller's command instances; register once after all subsystems. */
public final class ButtonBindings {
  private final CommandXboxController driver = new CommandXboxController(0);

  public ButtonBindings() {
    driver.getController().setLeftXDeadband(0);
    driver.getController().setLeftYDeadband(0);
    driver.getController().setRightXDeadband(0);
    Robot.drive.setDefaultCommand(
        Commands.run(
                () -> {
                  if (!RobotState.isTeleopEnabled()) {
                    Robot.drive.stopModules();
                    return;
                  }
                  double vx =
                      -MathUtil.applyDeadband(driver.getLeftY(), 0.08)
                          * DriveConstants.MAX_SPEED_MPS;
                  double vy =
                      -MathUtil.applyDeadband(driver.getLeftX(), 0.08)
                          * DriveConstants.MAX_SPEED_MPS;
                  double omega =
                      -MathUtil.applyDeadband(driver.getRightX(), 0.08)
                          * DriveConstants.MAX_OMEGA_RADPS;
                  // Driver forward follows alliance while odometry stays in the blue-origin field
                  // frame.
                  boolean red = MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED;
                  Robot.drive.driveFieldRelative(red ? -vx : vx, red ? -vy : vy, omega);
                },
                Robot.drive)
            .finallyDo(Robot.drive::stopModules)
            .withName("Teleop drive"));
    driver.rightTrigger().and(RobotState::isTeleopEnabled).whileTrue(new Shoot());
    driver.leftBumper().and(RobotState::isTeleopEnabled).onTrue(Robot.elevator.homeCommand());
    driver.a().and(RobotState::isTeleopEnabled).whileTrue(new Stow());
    driver.b().and(RobotState::isTeleopEnabled).whileTrue(OperatorCommands.forceFeed());
    driver.x().and(RobotState::isEnabled).onTrue(OperatorCommands.stopAll());
    driver.menu().and(RobotState::isEnabled).onTrue(OperatorCommands.stopAll());
  }
}
