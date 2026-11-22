# Provenance and extraction boundaries

This replacement template is based primarily on **Team 3749's 2026 robot repository at `cdbfa65`**, not the obsolete template architecture (`a819f19`). The 2026 checkout is an external reference and was not modified by this extraction. The new repository builds independently.

Retained/adapted foundations:

- AdvantageKit input logging, real/sim/replay lifecycle, URCL and build/Git metadata.
- Per-run autonomous result/fault context and explicit action lifetime cleanup.
- Bounded active pose correction and measured endpoint settling; playback/events now use native Choreo.
- Holonomic field-velocity feedforward plus pose feedback and its math tests.
- PhotonVision observation extraction, timestamp fallback, health/version diagnostics and uncertainty-based fusion.
- Event-branch automatic deploy snapshots.

New or deliberately reworked:

- Root-level Gradle project, current-year CI, explicit formatting, generated metadata outside tracked source.
- Consistent lowercase packages, explicit IO factory, corrected input-processing order and no-op replay IO.
- Canonical Roller, Elevator and Arm examples with real/sim IO and tests.
- Explicit reference provenance and homing timeout/interruption behavior; disabled-only confirmed assumed-position recovery.
- Guarded output paths, applied Spark runtime brake configuration, bounded startup configuration retry.
- Shared measured shot readiness, readiness-loss pause and separate B force feed.
- Native Choreo AutoFactory/AutoRoutine playback, splits, spatial/timed events, post-arrival branching, and disabled routine preparation.
- Native PathPlanner drivetrain-only navigation followed by active alignment; no custom navgrid or trajectory-validation layer.
- `LoggedPathfinder` is adapted from the AdvantageKit-compatible `LocalADStarAK` example linked by PathPlanner's documentation, with replay avoiding planner/thread construction: https://gist.github.com/mjansen4857/a8024b55eb427184dbd10ae8923bd57d .
- Configurable noisy two-absolute-encoder reconstruction and exact generalized CRT.
- A small deterministic test fixture, fake IO and full record/replay subprocess test; no dependency-injection/test framework beyond JUnit/WPILib.

## What was not copied

The 2026 shooting calculator/field targets, linear intake, hopper cycles, game-piece logic, LEDs/dashboard app bindings, old controller bindings and full seasonal autonomous chooser are not general-purpose template mechanisms. Their behavioral requirements must be deliberately implemented for a new robot rather than inherited accidentally. The old template's broken arm/elevator patterns and unused PathPlanner assets are removed.

`ExampleStraight.traj` is a small hand-authored analytic demonstration in Choreo's export format, not an optimized or hardware-qualified route. Use Choreo-generated routes with the actual robot's constraints for real autonomous work.

`src/test/resources/choreo/SweepNFill.traj` is an unchanged export from the reference revision. It preserves the known-good **`sweep n fill`** route geometry and marker timing (`deployIntake`, `autoScore`) as a regression fixture. Tests use native Choreo events with simple owned mechanism commands for those marker names; they do **not** port or qualify the old intake/shooting mechanisms. Do not deploy that fixture just because its path-following test passes.

## Version baseline

Java 17; Gradle 8.11; GradleRIO 2026.2.1; AdvantageKit 26.0.1; Choreo 2026.0.2; PathPlanner 2026.1.2; REVLib 2026.0.5; Phoenix 6 26.1.2; PhotonLib v2026.3.2. Vendor JSON files remain the authoritative dependency pins. Update WPILib, vendor libraries/native artifacts and CI image together, then run the complete test workflow.

WPILib license is preserved in `WPILib-License.md`; vendor libraries retain their own upstream licenses. Upstream testing patterns informed the fixture: WPILib's scheduler tests and deterministic simulation hooks, AdvantageKit's IO/replay model, and public team startup/math/simulation test examples. Public test visibility is not a claim about those teams' full internal practices.

References:

- https://docs.wpilib.org/en/stable/docs/software/wpilib-tools/robot-simulation/unit-testing.html
- https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/wpilibj/simulation/SimHooks.html
- https://docs.advantagekit.org/data-flow/recording-inputs/io-interfaces/
- https://github.com/wpilibsuite/allwpilib/blob/v2026.2.1/wpilibNewCommands/src/test/java/edu/wpi/first/wpilibj2/command/CommandTestBase.java
- https://github.com/Mechanical-Advantage/RobotCode2026Public/tree/b2923d6557d4c9bef62d26932cc8a66fea2e07a6
