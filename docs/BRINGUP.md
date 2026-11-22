# Review, bring-up and competition qualification

Keep this lightweight: one programmer reviews code, another person observes hardware safety when motion changes, and the result includes a SHA and log. A checklist is useful only if unchecked/unverified items stay honest.

## Before merge

Use the PR template and another programmer's review. For output safety, calibration, homing, drivetrain or high-energy changes, include the hardware/controls owner or mentor.

- State what an operator or autonomous routine will do differently.
- Identify actuator ownership, start/end behavior and disable behavior.
- Explain reference requirements, failure handling, limits and any manual override.
- Add/update the smallest regression test that catches the change.
- Run `./gradlew build` (unit/scheduler/sim tests, isolated startup/replay, format check).
- Record what was **not** physically tested. CI is not hardware approval.
- Verify paths, marker vocabulary, budgets and both-alliance transforms for autonomous changes.

Do not require a large framework or a multi-page design for a small gain change. Do require a reproducible reason and a safe bring-up check.

## Initial template commissioning

All real device-group flags default to false. Do not enable everything at once.

### 1. Inventory and no-motion startup

- Confirm team number in `.wpilib/wpilib_preferences.json`, robot network and software/firmware/vendor versions.
- Set unique CAN IDs/DIO ports, correct motor/encoder types and wiring.
- Check electrical current limits, inversion, gearing, wheel/drum dimensions and physical travel against drawings.
- Keep robot disabled and supported. Verify build SHA/dirty state and logging destinations.
- Confirm no controller construction on replay and no unintended hardware allocation while groups are disabled.
- Configure only the device group under test. For Spark configuration failures, stop and fix them; do not treat a failed write as successful.

### 2. Sensors before actuators

- Move supported mechanisms by hand, or use an independently safe procedure, to check sign, units and full travel.
- Verify absolute offsets, polarity, encoder scaling and wrap behavior. The Arm example assumes a direct one-turn duty-cycle sensor on the arm shaft; change IO if hardware differs.
- Check the home switch's electrical polarity, safe mechanical location and behavior when unplugged. A DIO input does not prove its own wiring health.
- Only set `ArmConstants.ABSOLUTE_CALIBRATED` / `DriveConstants.CALIBRATED` after measured calibration.
- For two-encoder reconstruction, complete [the dedicated acceptance checks](ABSOLUTE_POSITION.md#hardware-acceptance).
- Simulate disconnects and controller/encoder resets; verify faults are visible and outputs stop. A relative encoder reset can require re-reference/pose reset even if communication recovers.

### 3. One actuator, low energy

- Clear the area; provide an accessible DS disable/e-stop; restrain/support gravity-loaded mechanisms.
- Start at reduced voltage, speed, acceleration and load. Do not use the template's example values as engineered limits.
- Verify output polarity and emergency disable before closed-loop travel.
- Test outward-motion blocking at **both** travel ends and allowed motion back into range.
- Verify explicit `stop()` removes voltage. Verify separately whether brake mode/mechanics prevent unsafe sag or backdrive; software zero voltage is not a brake.
- Test homing success, timeout, sensor failure and interruption by X/reset/disable. Timeout must **not** establish verified zero.
- Test disabled-only, explicitly confirmed assumed position; verify `MANUAL_ASSUMPTION`, not `VERIFIED_HOME`, in the log. Document the physical reference used.

### 4. Closed-loop and coordination

- Characterize feedforward/gains and validate profiles at several goals and loads.
- Verify position/velocity tolerances use measurements; readiness must not just follow requested setpoints.
- Test normal shooting before readiness, readiness dwell, readiness loss, timeout, cancel and disable.
- Test B force feed separately. It may bypass shot gating, not health, configuration, voltage limits or physical safety.
- Check that every command ends/interruption removes its actuator demands. Test conflicts, not only happy-path completion.
- Live tuning requires deliberate enablement and review. Keep motor overrides out of dashboards unless an equally guarded, explicit test mode is implemented.

### 5. Drive and vision

- On blocks, verify FL/FR/BL/BR mapping, wheel/steering sign, gyro axes and module zero.
- Verify actual brake/coast changes reach the motors and failures are reported.
- At low speed, check robot-relative and field-relative driving, odometry distance/heading, pose reset and disable.
- Confirm the current field layout, measured camera transforms, PhotonVision versions, timestamps and rejection reasons.
- Verify camera disconnect/staleness, implausible poses and time skew do not corrupt estimation.
- Collect a real log and replay it. Inspect inputs, odometry, reference state and intended output differences—not merely that the program exits successfully.

### 6. Autonomous on clear field

- Start with a short generated route for the actual robot constraints; the analytic demo is desktop-only.
- Check chooser status, declared budgets, start pose and alliance before enabling.
- Test path joins, native marker ordering/ownership, readiness failures, automatic bounded recovery, measured endpoint settle, branch evaluation after arrival, and mode-transition cleanup.
- Configure PathPlanner with the actual field/clearance and measured robot model. Test navigate/align/stop, nearby targets, blocked/unreachable targets, planner wait timeout, both target coordinate conventions and replay. Set `NavigationConfig.HARDWARE_QUALIFIED` only after physical checks; the default is false.
- Test both alliances and repeat from measured starting-pose variation.
- Qualify game mechanisms independently and in the complete routine. A drive-only pass does not qualify scoring.

## Minimal qualification record

Copy this into the PR, issue or team notebook; do not create another required app:

```text
Date / robot / operators:
Source SHA + dirty state:
Configuration/calibration changes:
Subsystem or autonomous + qualification status:
Tests/build result:
Physical setup and safety observer:
Alliance and starting pose (autonomous):
Checks actually completed:
Observed result and log path:
Still unverified / known limitations:
Reviewer / next action:
Successful deploy confirmed? SHA on robot:
```

Autonomous statuses:

- **DRAFT:** authored but incomplete/unqualified.
- **SIM_TESTED:** automated path/control/logic tests passed; no physical claim.
- **HARDWARE_TESTED:** passed documented tests on the physical robot/configuration.
- **COMPETITION_APPROVED:** controls lead/driver representative explicitly approved the recorded version after repeatable complete runs.

Change status back when geometry, calibration, critical mechanism behavior or constraints invalidate prior evidence.

## At an event

Do not block an urgent safe fix behind ideal paperwork. Do not turn urgency into a false claim of verification.

1. State the symptom and smallest intended change to another programmer/controls owner.
2. Run the focused test plus build when feasible; if skipped, record why and mark unverified.
3. Review the diff/untracked files. On an `event*` branch, deploy automatically snapshots all nonignored changes before generating build metadata.
4. Confirm deployment actually succeeded and record the SHA **on the robot**. A Git snapshot alone only proves an attempted deploy.
5. Perform the shortest safe targeted hardware check; preserve its log.
6. Note rollback SHA and unresolved risks. After the match/event, add the regression test and complete review.

Normal tests/builds never auto-commit. Never store credentials, private data or unrelated generated files where an event snapshot can stage them.
