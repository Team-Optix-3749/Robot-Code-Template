package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.UUID;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.Timeout;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.wpilib.datalog.DataLogReader;

@Tag("process")
class NavigationProcessTest {
  @Test
  @Timeout(90)
  void asynchronousNativePathfindingReplaysLoggedResultsWithoutRunningPlanner() throws Exception {
    Path directory =
        Path.of("build/navigation-smoke", UUID.randomUUID().toString()).toAbsolutePath();
    Files.createDirectories(directory);
    String main = "frc.robot.testing.NavigationProcessMain";
    RobotProcessTest.runChild(
        directory.resolve("record.txt"), main, new String[] {"record", directory.toString()});
    Path source;
    try (var paths = Files.list(directory)) {
      source = paths.filter(p -> p.toString().endsWith(".wpilog")).findFirst().orElseThrow();
    }
    assertTrue(hasSuccess(source, "RealOutputs/Navigation/Result"));
    var originalOdometry = odometryFrames(source);
    assertTrue(
        originalOdometry.stream().anyMatch(frame -> frame.count() > 0),
        "Recording must contain sampled odometry rows");
    assertTrue(
        hasChangingWheelSamples(originalOdometry),
        "Recording must contain changing wheel-position samples");
    var original = plannerFrames(source);
    assertTrue(
        original.stream().anyMatch(frame -> frame.available() && frame.points().size() >= 4),
        "Recording must contain a real asynchronously generated path");
    Path output = directory.resolve("replayed.wpilog");
    RobotProcessTest.runChild(
        directory.resolve("replay.txt"),
        main,
        new String[] {"replay", source.toString(), output.toString()});
    assertEquals(
        original, plannerFrames(output), "Replay must restore planner availability and points");
    var replayedOdometry = odometryFrames(output);
    assertEquals(
        originalOdometry.size() - 1,
        replayedOdometry.size(),
        "Replay must publish every source cycle except the final undelimited EOF frame");
    assertEquals(
        originalOdometry.subList(0, replayedOdometry.size()),
        replayedOdometry,
        "Replay must preserve the ordered odometry count and sample frames");
    assertTrue(
        hasSuccess(output, "ReplayOutputs/Navigation/Result"),
        "Replay must actually execute navigation and verify arrival, not just copy inputs");
  }

  private record Frame(boolean available, List<Double> points) {}

  private record OdometryFrame(int count, List<Double> samples) {}

  private static List<OdometryFrame> odometryFrames(Path file) {
    var reader = new WPILOGReader(file.toString());
    var table = new LogTable(0);
    var result = new ArrayList<OdometryFrame>();
    reader.start();
    try {
      while (reader.updateTable(table)) {
        result.add(
            new OdometryFrame(
                table.get("Drive/Odometry/Count", 0),
                Arrays.stream(table.get("Drive/Odometry/Samples", new double[0]))
                    .boxed()
                    .toList()));
      }
    } finally {
      reader.end();
    }
    return result;
  }

  private static boolean hasChangingWheelSamples(List<OdometryFrame> frames) {
    double[] previous = null;
    for (OdometryFrame frame : frames) {
      if (frame.count() == 0 || frame.samples().size() < 10) continue;
      double[] current = new double[4];
      for (int i = 0; i < 4; i++) current[i] = frame.samples().get(2 + i * 2);
      if (previous != null) {
        for (int i = 0; i < 4; i++) if (current[i] != previous[i]) return true;
      }
      previous = current;
    }
    return false;
  }

  private static List<Frame> plannerFrames(Path file) {
    var reader = new WPILOGReader(file.toString());
    var table = new LogTable(0);
    var result = new ArrayList<Frame>();
    reader.start();
    try {
      while (reader.updateTable(table)) {
        var frame =
            new Frame(
                table.get("Navigation/Pathfinder/Available", false),
                Arrays.stream(table.get("Navigation/Pathfinder/Points", new double[0]))
                    .boxed()
                    .toList());
        if (result.isEmpty() || !result.get(result.size() - 1).equals(frame)) result.add(frame);
      }
    } finally {
      reader.end();
    }
    return result;
  }

  private static boolean hasSuccess(Path file, String name) throws Exception {
    var reader = new DataLogReader(file.toString());
    int id = -1;
    for (var record : reader) {
      if (record.isStart() && record.getStartData().name.equals("/" + name))
        id = record.getStartData().entry;
      else if (!record.isControl()
          && record.getEntry() == id
          && record.getString().equals("SUCCEEDED")) return true;
    }
    return false;
  }
}
