# Provenance and extraction boundaries

This template is based primarily on **Team 3749's 2026 robot repository at `cdbfa65`**, not the obsolete template architecture (`a819f19`). The 2026 checkout is an external reference and was not modified by this extraction. The new repository builds independently against the 2027 preview stack.

The source is pinned for attribution as Team 3749's 2026 checkout at `cdbfa65`. Upstream testing patterns informed the fixture: WPILib's scheduler tests and deterministic simulation hooks, AdvantageKit's IO/replay model, and public team startup/math/simulation test examples. Public test visibility is not a claim about those teams' full internal practices.

## What was retained or reworked

- AdvantageKit input logging, real/sim/replay lifecycle and build/Git metadata.
- Per-run autonomous result/fault context and explicit action lifetime cleanup.
- Bounded active pose correction and measured endpoint settling, played back through native Choreo routines, splits and events.
- Holonomic field-velocity feedforward plus pose feedback, with its math tests.
- PhotonVision observation extraction, health/version diagnostics and uncertainty-based fusion, now inside a separate `PoseEstimation` class.
- Event-branch automatic deploy snapshots.
- Explicit reference provenance, homing timeout/interruption behavior and disabled-only confirmed assumed-position recovery.
- Native PathPlanner drivetrain-only navigation followed by active alignment, with no custom navgrid or trajectory-validation layer.
- Configurable noisy two-absolute-encoder reconstruction and exact generalized CRT.
- A small deterministic test fixture, fake IO, fixed-timestamp odometry tests and full record/replay subprocess tests; no dependency-injection/test framework beyond JUnit/WPILib.

Deliberate redesigns: the project lives at the repository root with generated metadata outside tracked source; coordinated movements live under `commands/actions`; and drive odometry capture is separated from pose estimation. Startup, IO selection and fusion behavior are described in [ARCHITECTURE.md](ARCHITECTURE.md), with the logging and test workflow in [TESTING.md](TESTING.md).

`LoggedPathfinder` is adapted from the AdvantageKit-compatible `LocalADStarAK` example linked by PathPlanner's documentation, with replay avoiding planner/thread construction: https://gist.github.com/mjansen4857/a8024b55eb427184dbd10ae8923bd57d . Credits remain with its author.

## What was not copied

The 2026 shooting calculator/field targets, linear intake, hopper cycles, game-piece logic, LEDs/dashboard app bindings, old controller bindings and full seasonal autonomous chooser are not general-purpose template mechanisms. Their behavioral requirements must be deliberately implemented for a new robot rather than inherited accidentally. The old template's broken arm/elevator patterns and unused PathPlanner assets are removed.

`ExampleStraight.traj` is a small hand-authored analytic demonstration in Choreo's export format, not an optimized or hardware-qualified route. Use Choreo-generated routes with the actual robot's constraints for real autonomous work.

`src/test/resources/choreo/SweepNFill.traj` is an unchanged export from the reference revision. It preserves the known-good **`sweep n fill`** route geometry and marker timing (`deployIntake`, `autoScore`) as a regression fixture. Tests use native Choreo events with simple owned mechanism commands for those marker names; they do **not** port or qualify the old intake/shooting mechanisms. Do not deploy that fixture just because its path-following test passes.

## Version baseline

WPILib 2027.0.0-alpha-8 (Java 25, Gradle 9.4.1, Systemcore image 14+, FIRST Driver Station Alpha 7+); AdvantageKit 27.0.0-alpha-7; REVLib 2027.0.0-alpha-9; Phoenix 6 26.70.0-alpha-2; Choreo 2027.0.0-alpha-3; PathPlanner 2027.0.0-alpha-4.1; PhotonLib `dev-v2027.0.0-alpha-2-90-g36248706` (upstream commit `3624870651ebade5f0631d94ba6fd51dd8dcac86`); Commands v2 and CameraServer from the same WPILib tag. Vendor JSON files remain the authoritative dependency pins; the manifests are checked in so an upstream `latest` URL or Dev release refresh cannot move the pins. Commands v2 stays because the pinned Choreo `AutoFactory` and PathPlanner `PathfindingCommand` still use `org.wpilib.command2`. Every prerelease in this stack is incompatible with its predecessor, so a WPILib, vendor library or Photon bump requires re-pinning and re-verifying the whole set together.

PhotonLib is a pinned upstream **dev** artifact, not a tagged release; its Maven Java POM and linuxsystemcore JNI ZIP were reachable at pin time. Use the matching Photon coprocessor build when commissioning. `AprilTag.json`, `CameraServer.json` and `CommandsV2.json` come from the same WPILib alpha-8 tag and supply the Photon simulation dependencies (`apriltag-java`/`apriltag-cpp`, camera natives and command2). `fields-java` is a WPILib core dependency. No unofficial WPILib fork or alpha installer is used, and CI builds on the public Gradle Plugin Portal plus WPILib Maven.

REV StatusLogger (`com.revrobotics.util.StatusLogger`) replaces the archived URCL plugin, writing `.revlog` CAN logs on real startup; URCL is not registered. The field geometry and autonomous paths remain 2026 examples: `VisionConfig.APRILTAG_FIELD` loads `Fields.FRC_2026_REBUILT_WELDED`, and `SweepNFill` uses the 2026 rotational flip and 19.5 s example budget. Replace and qualify them after kickoff.

WPILib license is preserved in `WPILib-License.md`; vendor libraries retain their own upstream licenses.

References:

- https://github.com/wpilibsuite/allwpilib/releases/tag/v2027.0.0-alpha-8
- https://github.com/wpilibsuite/SystemcoreTesting#supported-software-versions
- https://docs.wpilib.org/en/stable/docs/software/wpilib-tools/robot-simulation/unit-testing.html
- https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/wpilibj/simulation/SimHooks.html
- https://docs.advantagekit.org/data-flow/recording-inputs/io-interfaces/
- https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/b2923d6557d4c9bef62d26932cc8a66fea2e07a6/src/main/java/org/littletonrobotics/frc2026/subsystems/drive/Drive.java
- https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/b2923d6557d4c9bef62d26932cc8a66fea2e07a6/src/main/java/org/littletonrobotics/frc2026/RobotState.java
- https://github.com/Mechanical-Advantage/AdvantageKit/blob/v26.0.1/template_projects/sources/spark_swerve/src/main/java/frc/robot/subsystems/drive/SparkOdometryThread.java
- https://docs.revrobotics.com/revlib/logs
- https://github.com/PhotonVision/photonvision/releases/tag/Dev