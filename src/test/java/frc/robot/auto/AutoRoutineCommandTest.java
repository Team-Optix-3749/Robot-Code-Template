package frc.robot.auto;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Robot;
import frc.robot.testing.FakeRobot;
import frc.robot.testing.RobotTestBase;
import java.util.concurrent.atomic.AtomicBoolean;
import org.junit.jupiter.api.Test;

class AutoRoutineCommandTest extends RobotTestBase {
  private AutoRoutineCommand session(String name) {
    var auto = new AutoRoutineCommand(name);
    auto.budget(2);
    return auto;
  }

  @Test
  void nativeActionsOwnTheirRequirementsAndAreCancelledOnModeChange() {
    var fake = track(new FakeRobot());
    enableAuto(AllianceStationID.Blue1);
    tick();
    var ended = new AtomicBoolean();
    var auto = session("Owned native commands");
    auto.start(
        Commands.run(() -> fake.feeder.setVoltage(3), Robot.feeder)
            .finallyDo(() -> ended.set(true)));
    scheduler.schedule(auto);
    tick(4);
    assertNotNull(scheduler.requiring(Robot.feeder));
    assertNotSame(auto, scheduler.requiring(Robot.feeder));
    assertTrue(auto.getRequirements().isEmpty());
    enableTeleop();
    tick(2);
    assertTrue(ended.get());
    assertEquals(0, fake.feeder.volts);
    assertEquals(AutoRunContext.Result.INTERRUPTED, auto.context().result());
  }

  @Test
  void unknownAllianceDoesNotStartActionsOrCancelUnrelatedCommands() {
    track(new FakeRobot());
    enableAuto(AllianceStationID.Unknown);
    tick();
    var unrelated = Commands.run(() -> {});
    scheduler.schedule(unrelated);
    var initialized = new AtomicBoolean();
    var auto = session("Unknown alliance");
    auto.start(Commands.runOnce(() -> initialized.set(true)));
    scheduler.schedule(auto);
    tick(3);
    assertFalse(initialized.get());
    assertTrue(scheduler.isScheduled(unrelated));
    assertEquals(AutoRunContext.Result.FAILED, auto.context().result());
  }

  @Test
  void missingInitialPoseFailsWithoutNativeKillCancellingUnrelatedCommands() {
    track(new FakeRobot());
    enableAuto(AllianceStationID.Blue1);
    tick();
    var unrelated = Commands.idle();
    var auto = session("Missing export");
    var path = auto.trajectory("__missing_test_export__");
    auto.start(
        Commands.sequence(auto.resetAtStart(path), auto.followAndSettle(path), auto.finish()));
    scheduler.schedule(unrelated, auto);
    tick(5);
    assertTrue(scheduler.isScheduled(unrelated));
    assertEquals(AutoRunContext.Result.FAILED, auto.context().result());
  }

  @Test
  void globalWatchdogStopsAllAndCancelsScheduledChildren() {
    var fake = track(new FakeRobot());
    enableAuto(AllianceStationID.Blue1);
    tick();
    var auto = session("Watchdog");
    auto.start(Commands.run(() -> fake.feeder.setVoltage(3), Robot.feeder));
    scheduler.schedule(auto);
    tick(1000);
    assertEquals(AutoRunContext.Result.TIMED_OUT, auto.context().result());
    assertEquals(0, fake.feeder.volts);
    assertNull(scheduler.requiring(Robot.feeder));
  }

  @Test
  void failedStageNeverInitializesTheNextAction() {
    track(new FakeRobot());
    enableAuto(AllianceStationID.Blue1);
    tick();
    var advanced = new AtomicBoolean();
    var auto = session("Stage timeout");
    auto.start(
        Commands.sequence(
            auto.action("Never ready", 0.1, Commands.idle()),
            Commands.runOnce(() -> advanced.set(true)),
            auto.finish()));
    scheduler.schedule(auto);
    tick(30);
    assertFalse(advanced.get());
    assertEquals(AutoRunContext.Result.FAILED, auto.context().result());
    assertFalse(scheduler.isScheduled(auto));
  }

  @Test
  void initializationAndCleanupExceptionsStillStopOutputs() {
    var fake = track(new FakeRobot());
    enableAuto(AllianceStationID.Blue1);
    tick();
    var child =
        new Command() {
          {
            addRequirements(Robot.feeder);
          }

          @Override
          public void initialize() {
            fake.feeder.setVoltage(3);
            throw new IllegalStateException("Initialization fault");
          }

          @Override
          public void end(boolean interrupted) {
            throw new IllegalStateException("Cleanup fault");
          }
        };
    var auto = session("Exceptions");
    auto.start(child);
    scheduler.schedule(auto);
    tick(5);
    assertEquals(AutoRunContext.Result.FAILED, auto.context().result());
    assertEquals(0, fake.feeder.volts);
    assertFalse(scheduler.isScheduled(auto));
  }

  @Test
  void cleanupExceptionCannotAdvanceSequence() {
    track(new FakeRobot());
    enableAuto(AllianceStationID.Blue1);
    tick();
    var advanced = new AtomicBoolean();
    var auto = session("Cleanup blocks advancement");
    var child =
        Commands.none()
            .finallyDo(
                () -> {
                  throw new IllegalStateException("Cleanup fault");
                });
    auto.start(
        Commands.sequence(
            auto.action("Cleanup", 0.1, child),
            Commands.runOnce(() -> advanced.set(true)),
            auto.finish()));
    scheduler.schedule(auto);
    tick(5);
    assertFalse(advanced.get());
    assertEquals(AutoRunContext.Result.FAILED, auto.context().result());
  }

  @Test
  void queuedTriggerCannotStartAnotherActionAfterFailure() {
    track(new FakeRobot());
    enableAuto(AllianceStationID.Blue1);
    tick();
    var advanced = new AtomicBoolean();
    var auto = session("Queued actions");
    auto.start(Commands.runOnce(() -> auto.context().fail("Deliberate failure")));
    auto.routine().active().onTrue(auto.own(Commands.runOnce(() -> advanced.set(true))));
    scheduler.schedule(auto);
    tick(4);
    assertFalse(advanced.get());
  }

  @Test
  void cancelAndDisableCleanUpNativeEventsWithoutCancellingUnrelatedCommands() {
    var fake = track(new FakeRobot());
    enableAuto(AllianceStationID.Blue1);
    tick();
    var unrelated = Commands.run(() -> {});
    var auto = session("Cancel");
    auto.start(Commands.run(() -> fake.feeder.setVoltage(3), Robot.feeder));
    scheduler.schedule(unrelated, auto);
    tick(4);
    auto.cancel();
    tick();
    assertEquals(0, fake.feeder.volts);
    assertTrue(scheduler.isScheduled(unrelated));
    assertNull(scheduler.requiring(Robot.feeder));
  }

  @Test
  void changedAllianceRefusesToFlipHalfwayThroughPlayback() {
    track(new FakeRobot());
    enableAuto(AllianceStationID.Blue1);
    tick();
    var auto = session("Alliance snapshot");
    auto.start(Commands.idle());
    scheduler.schedule(auto);
    tick(4);
    enableAuto(AllianceStationID.Red1);
    tick(2);
    assertEquals(AutoRunContext.Result.FAILED, auto.context().result());
    assertFalse(auto.context().flipped());
  }
}
