package frc.robot.auto;

import edu.wpi.first.wpilibj2.command.Commands;

/** Ordinary command compositions and native Choreo triggers, not a second autonomous recipe DSL. */
public final class Autos {
  private Autos() {}

  /** Analytic desktop demonstration only; qualify actual editor-generated paths on hardware. */
  public static AutoRoutineCommand exampleStraight() {
    var auto = new AutoRoutineCommand("Example straight");
    var path = auto.trajectory("ExampleStraight");
    auto.budget(AutoRoutineCommand.checkpointSeconds(path) + 0.2);
    auto.start(
        Commands.sequence(auto.resetAtStart(path), auto.followAndSettle(path), auto.finish()));
    return auto;
  }
}
