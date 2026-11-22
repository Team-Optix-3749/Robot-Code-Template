package frc.robot.testing;

import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.pathfinding.Pathfinder;
import edu.wpi.first.math.Pair;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import java.util.List;

/**
 * Deterministic path availability; native PathPlanner still generates and follows the trajectory.
 */
public final class FakePathfinder implements Pathfinder {
  public Translation2d start = new Translation2d(), goal = new Translation2d();
  public boolean providePath = true;
  public int requests;
  private boolean available;

  @Override
  public boolean isNewPathAvailable() {
    return providePath && available;
  }

  @Override
  public PathPlannerPath getCurrentPath(PathConstraints constraints, GoalEndState end) {
    available = false;
    var tangent = goal.minus(start).getAngle();
    return new PathPlannerPath(
        PathPlannerPath.waypointsFromPoses(new Pose2d(start, tangent), new Pose2d(goal, tangent)),
        constraints,
        null,
        end);
  }

  @Override
  public void setStartPosition(Translation2d value) {
    start = value;
    available = true;
  }

  @Override
  public void setGoalPosition(Translation2d value) {
    goal = value;
    available = true;
    requests++;
  }

  @Override
  public void setDynamicObstacles(
      List<Pair<Translation2d, Translation2d>> obstacles, Translation2d robot) {}
}
