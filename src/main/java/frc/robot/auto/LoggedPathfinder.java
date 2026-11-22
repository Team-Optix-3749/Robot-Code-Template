package frc.robot.auto;

import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPoint;
import com.pathplanner.lib.pathfinding.LocalADStar;
import com.pathplanner.lib.pathfinding.Pathfinder;
import edu.wpi.first.math.Pair;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.config.RuntimeConfig;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;

/**
 * PathPlanner-documented AdvantageKit adapter, adapted to avoid constructing any planner/thread in
 * replay. Logs asynchronous results, not a nondeterministic re-execution of the search algorithm.
 * Based on mjansen4857's LocalADStarAK example (see docs/PROVENANCE.md).
 */
public final class LoggedPathfinder implements Pathfinder {
  private final Pathfinder delegate;
  private final Inputs inputs = new Inputs();

  public LoggedPathfinder(RuntimeConfig.Mode mode) {
    this(mode, LocalADStar::new);
  }

  public LoggedPathfinder(RuntimeConfig.Mode mode, Supplier<Pathfinder> livePlanner) {
    delegate = mode == RuntimeConfig.Mode.REPLAY ? null : livePlanner.get();
  }

  @Override
  public boolean isNewPathAvailable() {
    if (delegate != null) inputs.available = delegate.isNewPathAvailable();
    Logger.processInputs("Navigation/Pathfinder", inputs);
    return inputs.available;
  }

  @Override
  public PathPlannerPath getCurrentPath(PathConstraints constraints, GoalEndState end) {
    if (delegate != null) {
      var path = delegate.getCurrentPath(constraints, end);
      inputs.points = path == null ? new double[0] : flatten(path.getAllPathPoints());
    }
    Logger.processInputs("Navigation/Pathfinder", inputs);
    if (inputs.points.length == 0) return null;
    if (inputs.points.length < 4 || inputs.points.length % 2 != 0)
      throw new IllegalArgumentException("Malformed replay path points");
    List<PathPoint> points = new ArrayList<>();
    for (int i = 0; i < inputs.points.length; i += 2) {
      if (!Double.isFinite(inputs.points[i]) || !Double.isFinite(inputs.points[i + 1]))
        throw new IllegalArgumentException("Non-finite replay path point");
      points.add(new PathPoint(new Translation2d(inputs.points[i], inputs.points[i + 1]), null));
    }
    return PathPlannerPath.fromPathPoints(points, constraints, end);
  }

  private static double[] flatten(List<PathPoint> points) {
    double[] values = new double[points.size() * 2];
    for (int i = 0; i < points.size(); i++) {
      values[2 * i] = points.get(i).position.getX();
      values[2 * i + 1] = points.get(i).position.getY();
    }
    return values;
  }

  @Override
  public void setStartPosition(Translation2d start) {
    if (delegate != null) delegate.setStartPosition(start);
  }

  @Override
  public void setGoalPosition(Translation2d goal) {
    if (delegate != null) delegate.setGoalPosition(goal);
  }

  @Override
  public void setDynamicObstacles(
      List<Pair<Translation2d, Translation2d>> obstacles, Translation2d robot) {
    if (delegate != null) delegate.setDynamicObstacles(obstacles, robot);
  }

  private static final class Inputs implements LoggableInputs {
    boolean available;
    double[] points = new double[0];

    @Override
    public void toLog(LogTable table) {
      table.put("Available", available);
      table.put("Points", points);
    }

    @Override
    public void fromLog(LogTable table) {
      available = table.get("Available", false);
      points = table.get("Points", new double[0]);
    }
  }
}
