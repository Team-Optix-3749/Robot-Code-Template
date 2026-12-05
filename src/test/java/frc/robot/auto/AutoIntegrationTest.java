package frc.robot.auto;

import static org.junit.jupiter.api.Assertions.*;
import static org.wpilib.units.Units.RadiansPerSecond;

import choreo.Choreo;
import choreo.auto.AutoTrajectory;
import choreo.trajectory.SwerveSample;
import frc.robot.Robot;
import frc.robot.config.RuntimeConfig.Mode;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.roller.Roller;
import frc.robot.testing.FakeRobot;
import frc.robot.testing.RobotTestBase;
import frc.robot.testing.TrajectoryFixtures;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.wpilib.command2.Commands;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;

class AutoIntegrationTest extends RobotTestBase {
  private void simulatedRobot() {
    Robot.drive = track(new Drive(Mode.SIM));
    Robot.roller = track(new Roller("Example", 20, false, Mode.SIM));
    Robot.feeder = track(new Roller("Feeder", 21, false, Mode.SIM));
    Robot.elevator = track(new Elevator(Mode.SIM));
    Robot.arm = track(new Arm(Mode.SIM));
  }

  private void runToEnd(AutoRoutineCommand command) {
    scheduler.schedule(command);
    for (int i = 0; i < 1000 && scheduler.isScheduled(command); i++) tick();
    assertFalse(scheduler.isScheduled(command));
    assertEquals(
        AutoRunContext.Result.SUCCEEDED, command.context().result(), command.context().failure());
  }

  @ParameterizedTest
  @CsvSource({"BLUE_1,false", "RED_1,true"})
  void sweepNFillUsesNativeEventsAndSettlesOnBothAlliances(
      AllianceStationID alliance, boolean flipped) throws Exception {
    simulatedRobot();
    enableAuto(alliance);
    tick(2);
    var raw = TrajectoryFixtures.sweepNFill();
    var auto = new AutoRoutineCommand("SweepNFill native regression");
    var path = auto.trajectory(raw);
    var fired = new ArrayList<String>();
    auto.event(
        path.atTime("deployIntake"),
        "Start roller",
        0.1,
        Commands.runOnce(
            () -> {
              fired.add("deployIntake");
              Robot.roller.requestVelocity(RadiansPerSecond.of(100));
            },
            Robot.roller));
    auto.event(
        path.atTime("autoScore"),
        "Stop roller",
        0.1,
        Commands.runOnce(
            () -> {
              fired.add("autoScore");
              Robot.roller.stop();
            },
            Robot.roller));
    auto.budget(AutoRoutineCommand.checkpointSeconds(path) + 0.2);
    auto.start(
        Commands.sequence(auto.resetAtStart(path), auto.followAndSettle(path), auto.finish()));
    runToEnd(auto);
    assertEquals(List.of("deployIntake", "autoScore"), fired);
    var endpoint = raw.getFinalPose(flipped).orElseThrow();
    assertTrue(endpoint.getTranslation().getDistance(Robot.drive.getPose().getTranslation()) < 0.1);
    assertEquals(
        frc.robot.subsystems.roller.Roller.ControlMode.STOPPED, Robot.roller.getControlMode());
    assertNull(scheduler.requiring(Robot.roller));
  }

  @ParameterizedTest
  @CsvSource({"BLUE_1,false", "RED_1,true"})
  void straightCompletesOnBothAlliances(AllianceStationID alliance, boolean flipped) {
    simulatedRobot();
    enableAuto(alliance);
    tick();
    runToEnd(Autos.exampleStraight());
    var raw = Choreo.<SwerveSample>loadTrajectory("ExampleStraight").orElseThrow();
    assertTrue(
        raw.getFinalPose(flipped)
                .orElseThrow()
                .getTranslation()
                .getDistance(Robot.drive.getPose().getTranslation())
            < 0.1);
  }

  @ParameterizedTest
  @CsvSource({"BLUE_1,true,A", "BLUE_1,false,B", "RED_1,true,A", "RED_1,false,B"})
  void endpointRecoveryPrecedesOneTimeBranchDecision(
      AllianceStationID alliance, boolean chooseA, String expected) {
    simulatedRobot();
    enableAuto(alliance);
    tick();
    var auto = new AutoRoutineCommand("Recover then branch");
    var first = auto.trajectory("ExampleStraight");
    var a = auto.trajectory(TrajectoryFixtures.branch(first.getRawTrajectory(), false));
    var b = auto.trajectory(TrajectoryFixtures.branch(first.getRawTrajectory(), true));
    var playbackDone = new AtomicBoolean();
    var condition = new AtomicBoolean(!chooseA);
    var decisions = new AtomicInteger();
    var selected = new ArrayList<String>();
    auto.budget(
        AutoRoutineCommand.checkpointSeconds(first)
            + Math.max(
                AutoRoutineCommand.checkpointSeconds(a), AutoRoutineCommand.checkpointSeconds(b))
            + 0.2);
    auto.start(Commands.sequence(auto.resetAtStart(first), auto.followAndSettle(first)));
    auto.event(first.done(), "Playback ended", 0.1, Commands.runOnce(() -> playbackDone.set(true)));
    auto.onArrival(
        first,
        auto.action(
            "Choose after arrival",
            Math.max(
                    AutoRoutineCommand.checkpointSeconds(a),
                    AutoRoutineCommand.checkpointSeconds(b))
                + 0.1,
            Commands.either(
                Commands.sequence(
                    Commands.runOnce(() -> selected.add("A")),
                    auto.followAndSettle(a),
                    auto.finish()),
                Commands.sequence(
                    Commands.runOnce(() -> selected.add("B")),
                    auto.followAndSettle(b),
                    auto.finish()),
                () -> {
                  decisions.incrementAndGet();
                  var end = first.getFinalPose().orElseThrow();
                  assertTrue(
                      end.getTranslation().getDistance(Robot.drive.getPose().getTranslation())
                          < 0.07);
                  return condition.get();
                })));
    scheduler.schedule(auto);
    for (int i = 0; i < 200 && !playbackDone.get(); i++) tick();
    assertTrue(playbackDone.get());
    assertEquals(0, decisions.get(), "Playback done is not verified arrival");
    // Test stimulus models an external localization disturbance, not production recovery behavior.
    var end = first.getFinalPose().orElseThrow();
    assertTrue(
        Robot.drive.resetPose(
            new Pose2d(end.getTranslation().plus(new Translation2d(0.35, 0)), end.getRotation())));
    tick(8);
    assertEquals(0, decisions.get(), "Must actively recover before branching");
    condition.set(chooseA); // Read AFTER recovery, not at routine creation or playback completion.
    for (int i = 0; i < 500 && scheduler.isScheduled(auto); i++) tick();
    assertEquals(List.of(expected), selected);
    assertEquals(1, decisions.get());
    var branchEndpoint = (chooseA ? a : b).getFinalPose().orElseThrow();
    assertTrue(
        branchEndpoint.getTranslation().getDistance(Robot.drive.getPose().getTranslation()) < 0.07);
    assertEquals(
        AutoRunContext.Result.SUCCEEDED, auto.context().result(), auto.context().failure());
  }

  @Test
  void failedRecoveryDoesNotFireArrivalOrAdvanceBranch() {
    track(new FakeRobot());
    enableAuto(AllianceStationID.BLUE_1);
    tick();
    var auto = new AutoRoutineCommand("Cannot reach checkpoint");
    var path = auto.trajectory(TrajectoryFixtures.stationary("Unreachable", 0.5, 0));
    var advanced = new AtomicBoolean();
    auto.budget(AutoRoutineCommand.checkpointSeconds(path));
    auto.start(auto.followAndSettle(path));
    auto.onArrival(path, Commands.runOnce(() -> advanced.set(true)));
    scheduler.schedule(auto);
    tick(260);
    assertFalse(advanced.get());
    assertEquals(AutoRunContext.Result.FAILED, auto.context().result());
    assertEquals(0, Robot.drive.getPose().getX());
  }

  @Test
  void nativeSplitLoadingAndSpatialTriggersRemainAvailable() {
    simulatedRobot();
    enableAuto(AllianceStationID.BLUE_1);
    tick();
    var auto = new AutoRoutineCommand("Native split and spatial triggers");
    AutoTrajectory path = auto.trajectory("ExampleStraight", 0);
    var raw = path.<SwerveSample>getRawTrajectory();
    var fired = new AtomicBoolean();
    auto.event(
        path.atTranslation(new Translation2d(1.5, 1), 0.12),
        "Spatial event",
        0.1,
        Commands.runOnce(() -> fired.set(true)));
    auto.budget(AutoRoutineCommand.checkpointSeconds(path) + 0.2);
    auto.start(
        Commands.sequence(auto.resetAtStart(path), auto.followAndSettle(path), auto.finish()));
    runToEnd(auto);
    assertTrue(fired.get());
    assertEquals(2.0, raw.getTotalTime(), 1e-6);
  }
}
