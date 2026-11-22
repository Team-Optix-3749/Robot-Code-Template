package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.util.datalog.DataLogReader;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.UUID;
import java.util.concurrent.TimeUnit;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.Timeout;

@Tag("process")
class RobotProcessTest {
  @Test
  @Timeout(90)
  void completeRobotRecordsAndReplaysInSeparateJvms() throws Exception {
    String run = UUID.randomUUID().toString();
    Path sourceDirectory = Path.of("build/smoke-logs", run).toAbsolutePath();
    Path replayDirectory = Path.of("build/replay-smoke", run).toAbsolutePath();
    Files.createDirectories(sourceDirectory);
    Files.createDirectories(replayDirectory);
    runChild(sourceDirectory.resolve("process.txt"), "record", sourceDirectory.toString());
    Path source;
    try (var files = Files.walk(sourceDirectory)) {
      source = files.filter(path -> path.toString().endsWith(".wpilog")).findFirst().orElseThrow();
    }
    var recorded = values(source);
    assertTrue(
        recorded.containsKey("Drive/Module0/DrivePositionMeters"), recorded.keySet().toString());
    assertTrue(recorded.containsKey("Arm/PositionRad"));
    assertTrue(
        recorded.getOrDefault("RealOutputs/Shooting/ReadinessReason", List.of()).contains("READY"));
    Path output = replayDirectory.resolve("replayed.wpilog");
    runChild(
        replayDirectory.resolve("process.txt"), "replay", source.toString(), output.toString());
    var replayed = values(output);
    assertEquals(
        replayableVelocities(source),
        replayed.get("Roller/Example/VelocityRadPerSec"),
        "Replay must reuse recorded inputs, not advance a desktop motor simulation");
    assertTrue(replayed.getOrDefault("ReplayMetadata/RuntimeMode", List.of()).contains("REPLAY"));
    assertTrue(
        replayed
            .getOrDefault("ReplayOutputs/Shooting/ReadinessReason", List.of())
            .contains("READY"));
    assertTrue(
        replayed
            .getOrDefault("ReplayOutputs/Roller/Feeder/ControlMode", List.of())
            .contains("VELOCITY"));
  }

  private static void runChild(Path console, String... args) throws Exception {
    runChild(console, "frc.robot.testing.RobotProcessMain", args);
  }

  static void runChild(Path console, String mainClass, String[] args) throws Exception {
    List<String> command = new ArrayList<>();
    command.add(Path.of(System.getProperty("java.home"), "bin/java").toString());
    command.add("-Djava.library.path=" + System.getProperty("java.library.path"));
    command.add("-cp");
    command.add(System.getProperty("robotTestClasspath"));
    command.add(mainClass);
    command.addAll(List.of(args));
    ProcessBuilder builder =
        new ProcessBuilder(command).redirectErrorStream(true).redirectOutput(console.toFile());
    // AdvantageKit explicitly forbids desktop HAL extensions (including DS/GUI) during replay.
    builder.environment().remove("HALSIM_EXTENSIONS");
    Process child = builder.start();
    try {
      assertTrue(child.waitFor(35, TimeUnit.SECONDS), "Robot child timed out; see " + console);
      assertEquals(
          0,
          child.exitValue(),
          () -> {
            try {
              return Files.readString(console);
            } catch (Exception ex) {
              return ex.toString();
            }
          });
    } finally {
      if (child.isAlive()) {
        child.destroyForcibly();
        child.waitFor(5, TimeUnit.SECONDS);
      }
    }
  }

  /** Use the public reader's cycle boundaries; EOF does not publish the final undelimited frame. */
  private static List<Object> replayableVelocities(Path source) {
    var reader = new org.littletonrobotics.junction.wpilog.WPILOGReader(source.toString());
    var table = new org.littletonrobotics.junction.LogTable(0);
    List<Object> values = new ArrayList<>();
    reader.start();
    while (reader.updateTable(table)) {
      double value = table.get("Roller/Example/VelocityRadPerSec", Double.NaN);
      if (Double.isFinite(value)
          && (values.isEmpty() || !values.get(values.size() - 1).equals(value))) values.add(value);
    }
    assertTrue(values.size() > 100, "Fixture must contain actual changing motor data");
    return values;
  }

  private static Map<String, List<Object>> values(Path path) throws Exception {
    var reader = new DataLogReader(path.toString());
    assertTrue(reader.isValid());
    Map<Integer, String> names = new HashMap<>();
    Map<String, List<Object>> values = new HashMap<>();
    for (var record : reader) {
      if (record.isStart()) {
        var start = record.getStartData();
        String name = start.name.startsWith("/") ? start.name.substring(1) : start.name;
        names.put(start.entry, name);
        values.putIfAbsent(name, new ArrayList<>());
      } else if (!record.isControl()) {
        String name = names.get(record.getEntry());
        if (name == null) continue;
        if (name.endsWith("VelocityRadPerSec")) values.get(name).add(record.getDouble());
        else if (name.endsWith("ReadinessReason")
            || name.endsWith("ControlMode")
            || name.endsWith("RuntimeMode")) values.get(name).add(record.getString());
      }
    }
    return values;
  }
}
