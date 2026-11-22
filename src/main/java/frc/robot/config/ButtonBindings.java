package frc.robot.config;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Robot;
import frc.robot.commands.ExampleActions;
import frc.robot.commands.Shoot;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.elevator.Elevator;

/**
 * Owns the exact command instances bound to this controller. Register once, after all subsystems.
 */
public final class ButtonBindings {
  private final CommandXboxController driver = new CommandXboxController(0);

  public ButtonBindings() {
    Robot.drive.setDefaultCommand(
        Commands.run(
                () -> {
                  if (!DriverStation.isTeleopEnabled()) {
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
                  // Driver forward follows alliance, but odometry stays in the blue-origin field
                  // frame.
                  boolean red =
                      DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue)
                          == DriverStation.Alliance.Red;
                  Robot.drive.driveFieldRelative(red ? -vx : vx, red ? -vy : vy, omega);
                },
                Robot.drive)
            .finallyDo(Robot.drive::stopModules)
            .withName("Teleop drive"));
    // Normal shooting and force feeding are intentionally different controls.
    driver.rightTrigger().and(DriverStation::isTeleopEnabled).whileTrue(new Shoot());
    driver.b().and(DriverStation::isTeleopEnabled).whileTrue(ExampleActions.forceFeed());
    driver.leftBumper().and(DriverStation::isTeleopEnabled).onTrue(Robot.elevator.homeCommand());
    driver
        .a()
        .and(DriverStation::isTeleopEnabled)
        .whileTrue(
            Robot.elevator
                .goalCommand(Elevator.Goal.STOW)
                .alongWith(Robot.arm.goalCommand(Arm.Goal.STOW)));
    // No kCancelIncoming: stop/reset must be able to abort homing or any coordinated action.
    driver.x().and(DriverStation::isEnabled).onTrue(ExampleActions.stopAll());
    driver.start().and(DriverStation::isEnabled).onTrue(ExampleActions.stopAll());
  }
}
