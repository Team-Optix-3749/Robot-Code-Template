package frc.robot.auto;

import choreo.util.ChoreoAllianceFlipUtil;
import com.pathplanner.lib.commands.PathfindingCommand;
import com.pathplanner.lib.pathfinding.Pathfinder;
import com.pathplanner.lib.pathfinding.Pathfinding;
import com.pathplanner.lib.util.FlippingUtil;
import frc.robot.commands.drive.DriveToPose;
import frc.robot.config.NavigationConfig;
import frc.robot.config.RuntimeConfig;
import frc.robot.config.VisionConfig;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.math.geometry.Pose2d;

/** PathPlanner setup; PathPlanner owns map loading, validation, and pathfinding. */
public final class Navigation {
  private final boolean ready;
  private final RuntimeConfig.Mode mode;

  public Navigation(RuntimeConfig.Mode mode) {
    this.mode = mode;
    configureField();
    ready = mode != RuntimeConfig.Mode.REAL || NavigationConfig.HARDWARE_QUALIFIED;
    if (ready) Pathfinding.setPathfinder(new LoggedPathfinder(mode));
    Logger.recordOutput("Navigation/HardwareInhibited", !ready);
  }

  /** Planner seam for deterministic tests; no planner or map logic is implemented here. */
  public Navigation(Pathfinder planner) {
    mode = RuntimeConfig.Mode.SIM;
    ready = true;
    configureField();
    Pathfinding.setPathfinder(java.util.Objects.requireNonNull(planner));
  }

  private static void configureField() {
    double fieldLength = VisionConfig.APRILTAG_FIELD.getFieldLength();
    double fieldWidth = VisionConfig.APRILTAG_FIELD.getFieldWidth();
    ChoreoAllianceFlipUtil.setFlipper(
        ChoreoAllianceFlipUtil.Flipper.rotatedAround(fieldLength, fieldWidth));
    FlippingUtil.fieldSizeX = fieldLength;
    FlippingUtil.fieldSizeY = fieldWidth;
    FlippingUtil.symmetryType = FlippingUtil.FieldSymmetry.kRotational;
  }

  public boolean ready() {
    return ready;
  }

  public String fault() {
    return ready ? "" : "Navigation hardware/model are not qualified";
  }

  /** Absolute blue-origin field target. Never flipped. Snapshot supplier at initialization. */
  public DriveToPose driveToPose(Pose2d target) {
    return driveToPose(() -> target);
  }

  public DriveToPose driveToPose(Supplier<Pose2d> target) {
    return new DriveToPose(this, target, false);
  }

  /** Blue-authored target, flipped once for red at initialization. Unknown alliance refuses. */
  public DriveToPose driveToAlliancePose(Supplier<Pose2d> blueTarget) {
    return new DriveToPose(this, blueTarget, true);
  }

  /** Optional native warmup, disabled-only and never during replay. */
  public Command warmup() {
    if (!ready || mode == RuntimeConfig.Mode.REPLAY) return Commands.none();
    return PathfindingCommand.warmupCommand()
        .onlyWhile(org.wpilib.driverstation.RobotState::isDisabled)
        .ignoringDisable(true);
  }
}
