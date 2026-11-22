package frc.robot.testing;

import choreo.trajectory.EventMarker;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import com.google.gson.Gson;
import com.google.gson.JsonParser;
import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;

public final class TrajectoryFixtures {
  private TrajectoryFixtures() {}

  public static SwerveSample sample(double t, double x, double y, double heading) {
    return new SwerveSample(t, x, y, heading, 0, 0, 0, 0, 0, 0, new double[4], new double[4]);
  }

  public static Trajectory<SwerveSample> stationary(String name, double x, double y) {
    return new Trajectory<>(
        name, List.of(sample(0, x, y, 0), sample(0.5, x, y, 0)), List.of(0), List.of());
  }

  /** Extend the analytic straight demo in +X or +Y for distinct branch-motion tests. */
  public static Trajectory<SwerveSample> branch(
      Trajectory<SwerveSample> straight, boolean vertical) {
    var samples =
        straight.samples().stream()
            .map(
                s ->
                    new SwerveSample(
                        s.t,
                        vertical ? 2 - (s.y - 1) : s.x + 1,
                        vertical ? s.x : s.y,
                        s.heading,
                        vertical ? -s.vy : s.vx,
                        vertical ? s.vx : s.vy,
                        s.omega,
                        vertical ? -s.ay : s.ax,
                        vertical ? s.ax : s.ay,
                        s.alpha,
                        new double[4],
                        new double[4]))
            .toList();
    return new Trajectory<>(vertical ? "B" : "A", samples, List.of(0), List.of());
  }

  /**
   * Parse a pinned export in test resources, without modifying Choreo's static deploy directory.
   */
  public static Trajectory<SwerveSample> sweepNFill() throws Exception {
    try (var stream = TrajectoryFixtures.class.getResourceAsStream("/choreo/SweepNFill.traj")) {
      if (stream == null) throw new IllegalStateException("Missing sweep n fill fixture");
      var json =
          JsonParser.parseReader(new InputStreamReader(stream, StandardCharsets.UTF_8))
              .getAsJsonObject();
      var samples = new ArrayList<SwerveSample>();
      var gson = new Gson();
      for (var item : json.getAsJsonObject("trajectory").getAsJsonArray("samples")) {
        var s = item.getAsJsonObject();
        samples.add(
            new SwerveSample(
                s.get("t").getAsDouble(),
                s.get("x").getAsDouble(),
                s.get("y").getAsDouble(),
                s.get("heading").getAsDouble(),
                s.get("vx").getAsDouble(),
                s.get("vy").getAsDouble(),
                s.get("omega").getAsDouble(),
                s.get("ax").getAsDouble(),
                s.get("ay").getAsDouble(),
                s.get("alpha").getAsDouble(),
                gson.fromJson(s.get("fx"), double[].class),
                gson.fromJson(s.get("fy"), double[].class)));
      }
      var events = new ArrayList<EventMarker>();
      for (var item : json.getAsJsonArray("events")) {
        var event = item.getAsJsonObject();
        var from = event.getAsJsonObject("from");
        events.add(
            new EventMarker(
                from.get("targetTimestamp").getAsDouble()
                    + from.getAsJsonObject("offset").get("val").getAsDouble(),
                event.get("name").getAsString()));
      }
      return new Trajectory<>(json.get("name").getAsString(), samples, List.of(0), events);
    }
  }
}
