# Testing without a robot

Run commands from the **repository root** using the WPILib 2026 Java 17 installation. Do not run from the removed `Template/` directory.

```sh
./gradlew test
./gradlew test --tests 'frc.robot.subsystems.roller.RollerTest'
./gradlew robotSmokeTest
./gradlew spotlessCheck
./gradlew build
```

`test` runs pure math, fake-IO safety, real scheduler and closed-loop simulation tests. `robotSmokeTest` launches complete recording/replay robots in separate JVMs. `build` includes both plus packaging and formatting checks. Neither normal builds nor tests commits or edits tracked source. `spotlessApply` is the explicitly requested formatting operation.

Reports:

- `build/reports/tests/test/index.html`
- `build/reports/tests/robotSmokeTest/index.html`
- XML results under `build/test-results/`
- Process console/log artifacts under `build/smoke-logs/`, `build/replay-smoke/`, and `build/navigation-smoke/`

CI runs `./gradlew build` in the 2026 WPILib container and uploads reports/process diagnostics even on failure. A green CI result is **not** hardware or competition approval.

## Which kind of test?

| Question | Test type | First example |
| --- | --- | --- |
| Does wrapped math/CRT return the correct result? | Pure JUnit, no HAL | `AbsolutePositionResolverTest`, `ChineseRemainderTest` |
| Does a bad sensor stop output? | Handwritten fake IO | `RollerTest`, `ElevatorTest`, `ArmTest` |
| Do interruption, bindings and requirements work? | Actual command scheduler | `ControllerBindingsTest`, `ShootTest`, `AutoRoutineCommandTest` |
| Does the controller reach its goal? | Physics simulation + stepped time | Mechanism simulation tests, `AutoIntegrationTest` |
| Does real startup order work and can the log replay? | Fresh robot subprocesses | `RobotProcessTest` |

A **fake** supplies measurements you choose and captures motor requests. It does not update position when voltage changes. A **sim** models how a mechanism responds. Use the fake to expose safety behavior precisely; use the sim to test closed-loop response. Avoid mocking WPILib scheduler internals. `FakePathfinder` controls path availability, while native PathPlanner still generates/follows its trajectory; the navigation subprocess separately exercises the real asynchronous LocalADStar planner and replay adapter.

## Your first fake-IO test

Add a test under the subsystem's matching package in `src/test/java`. Use `testing/RobotTestBase` for any scheduler, DriverStation or simulation-time work:

```java
class MyRollerTest extends RobotTestBase {
  @Test
  void stopsOnLostFeedback() {
    var io = new FakeRollerIO();
    var roller = track(new Roller("Test", io, RuntimeConfig.Mode.SIM));
    enableTeleop();
    tick(); // Populate healthy inputs.
    roller.requestVelocity(RadiansPerSecond.of(180));
    tick();
    assertTrue(io.volts > 0);

    io.connected = false;
    tick();
    assertEquals(0, io.volts);
    assertFalse(roller.atGoal());
  }
}
```

Use `track()` so hardware/simulation resources close even after an assertion fails. Helpers include `enableTeleop()`, `enableAuto(alliance)`, `disable()` and `tick(count)`. Each tick advances **exactly 20 ms** and runs the real scheduler once. `tick(50)` is one simulated second, not one second of wall-clock sleeping.

Do not call a subsystem's `periodic()` manually if the scheduler already owns it. Do not use `Thread.sleep()` for modeled durations. In subprocess tests, waiting for OS startup/process exit is a separate bounded wall-clock concern. The asynchronous-planner recording gives the background thread a short OS scheduling allowance between ticks; model/control durations still come only from stepped simulation time. Replay consumes recorded planner results rather than relying on that scheduling.

### Global state and fixture cleanup

Tests that use the scheduler/`Robot.*` run sequentially. The base fixture initializes HAL, controls DS mode/alliance/time, and clears commands, registered subsystems, active/default button loops, composed-command registrations and globals. Resources close in reverse order. Avoid static commands, permanent binding flags or mutable static mechanism configuration. Do not parallelize these tests without first removing their shared global state.

Only complete robot subprocesses start AdvantageKit's global Logger. Ordinary tests use IO/controller seams without restarting it. Do not use reflection, classes in WPILib's package, or private scheduler/Logger reset hacks.

## Expected regression coverage for a change

- New position mechanism: invalid/unreferenced startup, reference success/failure, invalid goals/measurements, limits and recovery direction, stop/hold, disable, interruption, and a sim goal.
- Homing: switch success, timeout without assumed zero, sensor fault, disable/cancel and conflicting stop. Manual assumption must remain explicit and distinguishable.
- Coordinated shooting: readiness dwell, readiness loss, invalid reference, timeout with **no feed**, force feed, requirements and cleanup.
- Autonomous: native Choreo splits and timed/spatial events, active recovery before arrival, both branch outcomes/alliance transforms, no advancement after recovery/deadline/cleanup failure, owned event cancellation and mode changes.
- Navigation: native PathPlanner generation/controller, nearby targets that still need precise alignment, runtime start/target sampling, drivetrain-only requirements, planner wait timeout, disable/cancel/fault stop, and fresh-process asynchronous record/replay. Path generation/map validation belongs to the libraries and editors, not duplicated test implementations.
- Reconstruction: rational relationships, wrap/noise/boundaries, ambiguity/inconsistency and no silent zero.

The `sweep n fill` integration tests exercise the pinned 2026 path and native Choreo marker timing on both alliances. Their mechanism commands are test stand-ins; they do not establish old mechanism correctness, physical tuning or game scoring performance.

## Record and replay

Normal desktop simulation writes to ignored `logs/`. Real hardware writes `/home/lvuser/logs`; URCL is registered on real startup. Build metadata records the source SHA/dirty state. Keep the original `.wpilog` when investigating an event issue.

CLI replay:

```sh
./gradlew simulateJava -Dreplay=true -DreplayLog=/absolute/path/to/match.wpilog
# Optional output location:
./gradlew simulateJava -Dreplay=true -DreplayLog=/absolute/path/to/match.wpilog \
  -DreplayOutput=/absolute/path/to/replayed.wpilog
```

Alternatively set `REPLAY=true` and `AKIT_LOG_PATH` for a directly launched JVM. For Gradle CLI use the `-D` form above so the build disables the default DriverStation extension. In the VS Code popup, uncheck **all** HAL simulation extensions for replay (GUI and DriverStation included). AdvantageKit deliberately refuses replay with extensions enabled. `replayWatch` remains available for AdvantageKit's watch workflow.

- Replay runs without real-time pacing.
- Every replay IO is no-op; `Logger.processInputs` restores source measurements **before** estimation/control.
- Real gains/configuration are selected, not desktop simulation gains.
- Chooser/tunables and DS/controller input are logged inputs, not unrecorded dashboard state.
- Output never overwrites the input path; the default adds `_replay`.
- Compare `RealOutputs/...` to `ReplayOutputs/...` in AdvantageScope. Changes can be intentional when testing new code/gains. Replaying a **simulation** log uses real gains too, so output voltage need not be identical.

`RobotProcessTest` records full startup, an actual bound homing action, a readiness-gated shot and disable. It launches replay in another JVM, verifies changing motor inputs are reused, and checks reconstructed readiness/feeding outputs. The expected input sequence comes from the public `WPILOGReader`, respecting its EOF cycle boundary; no private Logger API is used. Replay normally exits its JVM at EOF, which is why it is not run inside the shared JUnit JVM.

`NavigationProcessTest` additionally records a real asynchronous LocalADStar path and successful navigate/align/stop. Its fresh replay JVM verifies restored availability/path points and successful arrival with no live planner construction. It uses PathPlanner's normal map behavior; it does not create a custom navgrid.

These are reproducible smoke tests, not substitutes for replaying representative **real competition logs**, checking vision/odometry and reviewing intentional output differences.

Log compatibility depends on mechanism names, input paths and schema. This replacement does not provide a schema adapter for the old seasonal 2026 robot logs (`Swerve/...`, old intake/shooter identities, etc.). Replay those with the matching 2026 robot revision, or deliberately implement/test a migration adapter; do not assume a new template can reconstruct missing or differently named inputs.

## Troubleshooting

- **Java not found/wrong version:** select WPILib's Java 17 and configure `JAVA_HOME`; do not rely on an unrelated system JDK.
- **JNI/native loading failure:** use matching WPILib/vendor versions and the full Gradle test task, which extracts desktop natives. Do not copy arbitrary native libraries into source.
- **No tests / wrong report:** `test` excludes the `process` tag; run `robotSmokeTest` for subprocess tests.
- **Formatting failed:** run `./gradlew spotlessApply`, review the diff, then rebuild. The build never silently reformats code.
- **Process smoke failed:** inspect that run's `process.txt` before changing timeouts. Hanging or crashing startup should fail, not be hidden with longer sleeps.
- **Sim passes but hardware fails:** check ratios, polarity, calibration, current limits, transport health and mechanical loading. The simulations are deliberately approximate.
