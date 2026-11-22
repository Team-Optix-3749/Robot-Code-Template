package frc.robot.config;

import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.path.PathConstraints;
import edu.wpi.first.math.system.plant.DCMotor;

/** Pathfinding physical model. Example values are NOT measured robot configuration. */
public final class NavigationConfig {
  private NavigationConfig() {}

  public static final boolean HARDWARE_QUALIFIED = false;
  public static final double ROBOT_MASS_KG = 50.0;
  public static final double ROBOT_MOI_KG_M2 = 6.0;
  public static final double WHEEL_COF = 1.0;
  public static final double NAVIGATION_TIMEOUT_S = 10.0;
  public static final PathConstraints CONSTRAINTS = new PathConstraints(2.0, 2.0, 4.0, 8.0);

  public static RobotConfig robotConfig() {
    return new RobotConfig(
        ROBOT_MASS_KG,
        ROBOT_MOI_KG_M2,
        new ModuleConfig(
            DriveConstants.WHEEL_RADIUS_METERS,
            DriveConstants.MAX_SPEED_MPS,
            WHEEL_COF,
            DCMotor.getNEO(1).withReduction(DriveConstants.DRIVE_GEAR_RATIO),
            DriveConstants.DRIVE_CURRENT_LIMIT_AMPS,
            1),
        DriveConstants.MODULE_TRANSLATIONS);
  }
}
