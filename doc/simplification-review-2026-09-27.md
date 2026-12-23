# Simplification review: main-2027-alpha7 with PR 57, and open issues

**Date:** 2026-09-27
**Applies to:** `main-2027-alpha7` at `207aa91` with PR 57 (`can-health` at `39a1c4d`) merged, and open issues 31–52. Line references point into that code.

**Basis markers.** Every claim carries one or more of these:

| Mark | Meaning |
|---|---|
| ✔ | Checked directly in the code, or measured |
| R | A reviewer read the code or the library source; not re-checked |
| D | Derived by reasoning; not run |
| 🤖 | Needs a robot session to confirm |

**Size.** About 650 lines are removable. This is a sum of per-suggestion estimates (D), not a measurement.

---

## 1. Bugs to fix

Fix these before the cleanup.

| # | Where | Problem | Fix | Basis |
|---|---|---|---|---|
| 1 | [Vision.java:75-92](../src/main/java/frc/robot/subsystems/vision/Vision.java#L75-L92), [VisionFilter.java:273](../src/main/java/frc/robot/subsystems/vision/VisionFilter.java#L273) | `lastAcceptedPose[]` and `lastAcceptedTimestamp[]` are allocated and read, but never written. `velocityConsistency` and `yawConsistency` are not in `DEFAULT_ENABLED_TESTS`, and `gyroYawSupplier.get()` runs for every observation with its result unused. The failing `VisionFilterTest > yawConsistency > Rejects ambiguous PnP solution with wrong yaw` scores with the default set, which leaves out the yaw check, so both poses score 0.7123087581948762. | Either enable both checks and write the last-accepted pose after fusion, or delete the checks, the arrays, `gyroYawSupplier`, the `VELOCITY_*` constants and their tests. | ✔ code and test run |
| 2 | [VisionFilterTest](../src/test/java/frc/robot/subsystems/vision/VisionFilterTest.java) `velocityCheckUsesPreviousPose` (around :721) | Passes for the wrong reason. The velocity check is disabled, and the "impossible" pose at x = 18.0 lies outside the field (16.518 m), so `withinBoundaries` causes the score drop. | Delete the case, or pass an explicit test set. | R, D |

---

## 2. Removals

### 2a. Safe: only the compiler is affected (no runtime behavior changes)

| Item | Evidence | Size | Basis |
|---|---|---|---|
| **`DriveCommands` unused variants** | `fieldRelativeJoystickDrive`, `robotRelativeJoystickDrive`, `getChassisAimingCommand`, `joystickDriveAtFixedOrientation` and `joystickDrivePointedForward` have 0 callers. `pointAtTarget` has 0 callers and is also broken: `toRobotRelative` on (0, 0, ω) does nothing, and its yaw source `Vision.getTargetX` throws `RuntimeException`. | ~110 lines | R |
| **`TunerSwerveDrivetrain`** ([DriveConstants.java:363-433](../src/main/java/frc/robot/subsystems/drive/DriveConstants.java#L363-L433)) | Tuner X boilerplate. 0 references outside the declaration. | ~70 lines | ✔ grep |
| **`MAX_CHASSIS_ACCELERATION`, `MAX_CHASSIS_ANGULAR_ACCELERATION`** ([DriveConstants.java:135-141](../src/main/java/frc/robot/subsystems/drive/DriveConstants.java#L135-L141)) | 0 references outside the declaration. | 4 lines | ✔ grep |
| **GyroIO `odometryYawTimestamps`, `calibrated`** | Written in `GyroIOBoron`, never read. | ~6 lines | ✔ grep |
| **Small dead members** | `Util.nearlyEqual` ([Util.java:32](../src/main/java/frc/lib/Util.java#L32)); `AutoSelectorIO.getRotarySwitchPosition`; `AutoSelector.getInitialPose`; `AllianceSelector.getAllianceColorChange` and `getAgreementInAllianceColor`; `ControllerSelector.ControllerType.RADIOMASTER` and `PS4` (`PS4("P")` would match any controller name that contains "p"); `Field.centerField_*` and `Region.contains/getCenter`; `LEDStrip.getLength`; `GameState.getAlliance`. | ~120 lines | R |
| **`KernelLogMonitor` no-ops** | `stop()` is `@Deprecated` and empty. `isRunning()` has 0 callers. `running` is never set false, so its guards are unreachable. The monitor is started three separate ways. | ~25 lines | R |
| **Repo leftovers** | `generate_projects.sh` and `build_generated_projects.sh` pin `2025.3.2` and read directories that don't exist. `build.gradle:58` `includeDesktopSupport` has 0 uses. | small | R |
| **2026-season scripts** | `scripts/energy_analysis.py`, `energy_feeder_auto_q54.py`, `moi_regression.py` and `pdh_current_boxplot.py` analyze Spindexer/Kicker/Turret/Flywheel logs; none of those mechanisms exist here. Move them to the 2026 repo, or delete them. | — | R |

### 2b. Needs a decision or a robot check

| Item | Consideration | Basis |
|---|---|---|
| **Profiling scaffolding** in Robot, Drive, Module and Vision (~90 lines, `PROFILING_ENABLED = false`) | Delete it rather than converting it to a runtime boolean as #41 plans. The CommandScheduler watchdog already prints per-subsystem timing on a loop overrun. | R (watchdog behavior not re-checked) |
| **`Faults/*` booleans:** [Drive.java:235](../src/main/java/frc/robot/subsystems/drive/Drive.java#L235), [Module.java:113-114](../src/main/java/frc/robot/subsystems/drive/Module.java#L113-L114), and Vision | They repeat the condition of an `Alert`, and AdvantageKit logs every Alert. Nothing reads the keys. The alerts `turnEncoderDisconnected`, `setupFailed`, `firmwareBlocked`, and the bus and chain alerts have no `Faults/*` twin, so the convention is mixed. Pick one. Removing the four remaining keys matches the majority. The cost is that alert text arrays are harder to plot than a per-device boolean. | ✔ grep |
| **`Robot.logHIDs`, most of `GameState.logValues`** | They duplicate AdvantageKit's `LoggedDriverStation` (joystick names, axes, buttons, POVs; DS/FMS attached, match type and time, game data, robot mode). `GameState` has an `IsAutonomus` typo that duplicates `RobotMode`. Check the AdvantageScope layouts before removing. | R |
| **`CanandgyroThread`** (~125 lines) | ReduxLib's `getYaw()`, `isConnected()` and `isCalibrating()` read cached CAN frames or atomics. The 100 Hz copy thread adds up to 10 ms of staleness and nothing else. `GyroInputs.getTimestamp()` has 0 callers. The chain monitor reads the gyro's connection through `gyroInputs.connected`, which keeps working if `GyroIOBoron` reads the device directly. | R source read; D non-blocking; 🤖 |

---

## 3. Dedupe and simplify

### Robot and drive

- **Driver bindings** ([Robot.java:414-542](../src/main/java/frc/robot/Robot.java#L414-L542)). `bindZorroDriver`, `bindXboxDriver` and `bindKeyboardDriver` each repeat the same `drive.setDefaultCommand(joystickDrive(...))` and the same heading-reset `onTrue`. Extract `bindDriver(DriverController, Trigger)`, and use `controller::getXTranslationInput` in place of the wrapping lambdas. ✔
- **Module constants** ([DriveConstants.java:312-360](../src/main/java/frc/robot/subsystems/drive/DriveConstants.java#L312-L360)).
  - The module constants are built from `MODULE_DEVICES.get(i)`, in the same FL, FR, BL, BR order as [`MODULE_TRANSLATIONS`](../src/main/java/frc/robot/subsystems/drive/DriveConstants.java#L63).
  - Each call passes `WHEEL_BASE.div(±2.0), TRACK_WIDTH.div(±2.0)`, which repeats `MODULE_TRANSLATIONS[i]`, and picks `INVERT_LEFT_SIDE` or `INVERT_RIGHT_SIDE` by hand.
  - Replace each call with `module(i)`. It reads `MODULE_DEVICES.get(i)` and `MODULE_TRANSLATIONS[i]`, and chooses the inversion from the sign of the translation's Y.
  - About 10 lines. It also removes the chance of a location that disagrees with the kinematics. ✔ (R: `getMeasureX`/`getMeasureY` seen in the alpha-6 jar; alpha-7 assumed.)
- **`DRIVETRAIN_SPEED_LIMIT`** ([DriveConstants.java:121](../src/main/java/frc/robot/subsystems/drive/DriveConstants.java#L121)) multiplies and divides by 2π. It reduces to `0.9 · r · freeSpeed / reduction`. ✔
- **Drive `periodic()` and `runVelocity()`.**
  - Merge the two consecutive `if (RobotState.isDisabled())` blocks ([Drive.java:186,193](../src/main/java/frc/robot/subsystems/drive/Drive.java#L186-L196)). The comment on the first block, which explains why the modules must stop every disabled loop, still applies after the merge.
  - The second `desaturateWheelVelocities` ([Drive.java:300](../src/main/java/frc/robot/subsystems/drive/Drive.java#L300)) is self-described as "(Optional but usually unnecessary)". Remove it.
  - Make `emptyModuleStates` `static`.

  ✔
- **Module IO.**
  - `setDriveOpenLoop` and `setTurnOpenLoop` repeat the same output-type switch, and each records a `setControl` status.
  - Both sim IOs repeat the single-sample odometry fill.
  - `ModuleIOSimWPI` uses `0.02` where `ModuleIOSimTalonFX` uses `Robot.defaultPeriodSecs`.
  - `driveKs` only mirrors `driveFrictionVolts`.

  ✔

### Autos and commands

- **Blue/Red auto pairs.** `B_/R_DriveOutAuto` and `B_/R_BranchExampleAuto` differ only in `Blue*` vs `Red*`. Use one class per auto, taking an `Alliance` (~70 lines).
  - **Catch:** `AutoMode`'s constructor calls the virtual `getName()` before subclass fields are set. Pass the alliance to `super`, and have `getName()` return the `R_`/`B_` names that `AutoSimTest` checks.
  - **Pick the path by the alliance argument.** Select the Blue or Red Choreo trajectory from the `Alliance` passed in. Choreo's own flipping reads the DS alliance, and this robot takes its alliance from a switch. R
- **Initial trajectory.** Each auto repeats a field, a `getInitialTrajectory()` override, and `routine.active().onTrue(sequence(t.resetOdometry(), t.cmd()))`. A base `startWith(AutoTrajectory)` removes about 25 lines. Both changes make #38 smaller. R
- **`DriveCommands` angle controller.** It is built three times. One `createAngleController()` gives #33's tunables a single hook. R

### Vision

- **`VisionThread` snapshot.** The hand-written `VisionIOInputsSnapshot` copies seven fields in three places. The generated `VisionIOInputsAutoLogged.clone()` already deep-copies them (~45 lines). R
- **Per-camera logging** is computed every loop, but both flags that would log it are `false`. `cameraPassRate` is hard-coded to four entries. `ObservationScore` and `FusedCameraCount` are recorded inside a loop, so only the last value survives (~50 lines). R
- **`VisionConstants`.**
  - Five unit/double twin pairs.
  - `MAX_STD_DEV` appears only in a comment.
  - The `public static` fields are not `final`.
  - The "Previously… / Analysis showed…" comments use history framing and cite numbers that disagree with the code (0.6 vs 0.65, 1.3x vs 1.4).

  R
- **`VisionFilter.TestContext`.** A builder with five setters and five getters, plus preallocated clusters "to avoid allocations", although each call still allocates. Above 32 observations it silently skips fusion. A record plus a per-call union-find is simpler (~60 lines; medium test churn). R

### lib

- **`AutoSelector`** ([AutoSelector.java:33-70](../src/main/java/frc/lib/autoselect/AutoSelector.java#L33-L70)).
  - The `EventLoop`/`BooleanEvent` exists only to call `updateAuto()`, and it polls before `updateInputs`, which adds one loop of lag.
  - Initialize `Optional.empty()` and assign after `updateInputs` (~25 lines). Then update the lag comment in `PreMatchDisplay.java:181`.
  - `AutoSelectorTest` and `PreMatchDisplayTest` cover this path.

  R
- **`ControllerSelector`** ([ControllerSelector.java:307-362](../src/main/java/frc/lib/input/ControllerSelector.java#L307-L362)). The driver and operator search loops are near-identical, and the `@param bindingCallback` at :143 names a parameter that doesn't exist. R

### Tests

- Delete the two vision cases that test disabled checks (bugs 1 and 2).
- **Duplicated helpers:**
  - `reversed()`/`concat()` appear in both `AutoModeTest` and `AutoSimTest`.
  - The trajectory loader appears in `ChoreoTrajTest.load` and `AutoSimTest.poses`.
  - The switch bit-encoding appears in `AutoSelectorTest` and `AutoSimTest`.
  - The module x/y extraction appears in `ChoreoForceTest` and `ChoreoConfigParityTest`.

  Move them into `ChoreoProjectFiles` or a sibling helper. R
- **Tests of JDK or generated behavior:**
  - About 110 lines of `KernelLogMonitorTest` test Java-generated record methods, the enum size, or `LinkedBlockingQueue` behavior. Seven `setAccessible` calls reach private members. Make `extractTimestamp` and the categorizer package-private static pure functions and test them directly. R
  - `DriveConstantsTest.moduleDevicesCannotBeReplaced` checks that `List.of(...)` rejects `set`, which is JDK behavior. Drop it. ✔
- **`VisionFilterTest`** (1,302 lines):
  - The pitch, roll, height, boundary, tag-count, distance and sigmoid groups fit `@ParameterizedTest`.
  - `TestContextTests` covers only builder getters and setters.
  - `emptyTestSetEdgeCase` accepts "NaN or 1.0".
  - `FIELD_X`/`FIELD_Y` (16.54 × 8.21) are stale compared with the layout (16.518 × 8.043).

  R
- **HAL-free extraction.** This follows the project rule of extracting pure logic.
  - `ModuleTest` exercises turn-zero seeding through Preferences. Make the seeding decision a pure function, like `canUseTurnZero`.
  - `ForceFeedforwardTest` initializes HAL for all seven cases, but three are pure static.
  - `AutoSimTest.switchesSelectTheAllianceAuto` needs only selector logic.
  - `ZorroControllerTest` calls `HAL.initialize()`.

  R
- `FieldLayoutTest` overlaps `FieldGeometryTest.fieldSizeMatchesTheAprilTagLayout`. R

### Build and docs

- **Spotless targets** use `fileTree(".")` excluding only `build`, and `compileJava` depends on `spotlessApply`. Every compile therefore reformats ignored local files (`networktables.json`, `simgui*.json`). Narrow the targets. R, D
- **README:**
  - The badge points to a nonexistent `workflows/build.yml`.
  - It says WPILib 2026, Java 17 and roboRIO; the build uses 2027 alpha-7, Java 25 and SystemCore.
  - It says `simulateJava`, but `./gradlew run` launches the sim.
  - The asset path example says `Rebuilt`.

  `doc/CONTRIBUTING.md` repeats the 2026/Java 17 text. R
- **`doc/`:**
  - `TWEAKS.md` and `DEFENSIVE_GUARDS.md` describe subsystems that don't exist (Launcher, Feeder, Hopper, Intake, Hood, Turret).
  - `DEFENSIVE_GUARDS.md` uses "(NEW)" labels, and `DRIVE_HEADING_REFACTOR.md` says "before this refactor". Both are history framing.
  - `VISION_FILTER_TUNING.md` and `VISION_TESTS.md` cite `minScore = 0.6` and describe `velocityConsistency` as active.

  R

---

## 4. CAN health code

1. **Background CAN status reader** ([LoggedCANBus.java:52-126](../src/main/java/frc/lib/hardware/LoggedCANBus.java#L52-L126), `CANBusHealth`).
   - The reader exists because CTRE documents `CANBus.getStatus()` as blocking for up to 1 ms. That is a worst case, not a measurement.
   - Time the call on the robot. If the cost is acceptable, read synchronously in `log()`, or on every Nth call.
   - Then remove the reader machinery:
     - `Sample`, the `Notifier`, `sequence`, `start()` and `read()`;
     - `sampleCount`;
     - the stale detection (`STALE_SECONDS`, `previousSampleCount`, `lastSampleChangeTime`);
     - the Robot `start()` calls.
   - About 55 lines, plus the stale tests.

   🤖
2. **`restartRose` vs `busOffRose`.** If a controller restart always follows a bus-off, drop the restart-count trigger and its tests. 🤖
3. **#50 fields.** Remove `busUtilization`, and possibly `busErrorCount`, once the robot comparison with SystemStats is done. `sampleCount` goes with item 1. 🤖
4. **Chain trace.** The chain hint is off while `CHAIN_ORDER_TRACED` is null, as it is on both buses. Trace SC0 and SC1, reorder the device lines to match, and set it. 🤖
5. **CANcoder config apply timing.**
   - `Module.setTurnZero` and the first `periodic()` apply the CANcoder config on the main loop with Phoenix's default timeout (✔ code).
   - Time these calls in the robot session.
   - If they overrun the loop, move the apply off the main loop, or give it a short explicit timeout.

   D: the default timeout is assumed, not looked up. 🤖

---

## 5. Changes that make open issues smaller

| Issue | Change |
|---|---|
| #43 OnboardIMU | Remove `CanandgyroThread` and `odometryYawTimestamps` first, so the Boron-plus-IMU `GyroIO` reads the devices directly. Give the IMU its own entry in `Drive.canConnections()` if it sits on a traced chain. |
| #41 OpMode variants | Delete the profiling code first, so only `VISION_ENABLED` and `TRAJECTORY_FORCE_FF` remain to convert. |
| #33 tunables | Build the `DriveCommands` angle controller in one `createAngleController()`, so tunables hook in at one place. |
| #38 event markers, #37 warmupCmd, #31 Commands v3 | Consolidate the Blue/Red autos first, so there are fewer classes to bind events in, warm up and migrate. |
| #50 CAN bus fields | Remove `busUtilization` (and maybe `busErrorCount`) after the robot comparison. Remove `sampleCount` with the background reader (section 4, item 1). |
| #44 mechanism tests | Build the "each control component is connected" check on `Drive.canConnections()`. |

---

## 6. Suggested order

1. Fix the bugs in section 1, with a test for each where the logic is pure.
2. Make the compile-only removals in section 2a, one PR per group: DriveCommands, DriveConstants, GyroIO, small dead members, KernelLogMonitor, repo leftovers.
3. Do the section 4 items after the robot session measures them.
4. Do the dedupe work in section 3, starting with the Robot driver bindings, the module locations and the autos.
5. Handle the items in section 2b in the next robot session.
