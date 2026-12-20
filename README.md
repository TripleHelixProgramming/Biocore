# Biocore — FRC 2363 2027 Robot Code
[![Build (Simulation)](https://github.com/TripleHelixProgramming/Biocore/actions/workflows/build-simulation.yml/badge.svg)](https://github.com/TripleHelixProgramming/Biocore/actions/workflows/build-simulation.yml)
[![Build (Systemcore)](https://github.com/TripleHelixProgramming/Biocore/actions/workflows/build-systemcore.yml/badge.svg)](https://github.com/TripleHelixProgramming/Biocore/actions/workflows/build-systemcore.yml)

Java robot code for the 2027 FRC season, built on [WPILib](https://docs.wpilib.org) and [AdvantageKit](https://docs.advantagekit.org/).

## Contributing

See [How to Contribute](doc/CONTRIBUTING.md) for the full workflow: environment setup, branching, conflict resolution, formatting, and PR review requirements.

---

## Documentation

### Architecture

| Doc | What it covers |
|-----|---------------|
| [Drive Subsystem: Pose and Heading](doc/DRIVE_HEADING_REFACTOR.md) | Why there is one rotation source of truth, how `Drive` and `DriveCommands` divide responsibilities, what `setPose` and `getHeading` do |
| [I/O Architecture: Background Threading](doc/TWEAKS.md) | Why sensor reads happen on background threads, how Phoenix 6 auto-refresh works, deferred logging pattern, profiling infrastructure |
| [Defensive Guards](doc/DEFENSIVE_GUARDS.md) | Philosophy for numerical guard placement (NaN, division by zero), where guards exist and why |

### Subsystems

| Doc | What it covers |
|-----|---------------|
| [LED System](doc/LED.md) | Physical strip layout, series/portion definitions, display functions, how to add custom patterns |
| [Pneumatics Simulation](doc/pneumatics-sim.md) | Physics model behind `PneumaticsSimulator` — ideal gas law, Cv flow, compressor model, piston dynamics |

### Vision

| Doc | What it covers |
|-----|---------------|
| [Vision Calibration and Validation](doc/VISION_CALIBRATION_AND_VALIDATION.md) | Camera intrinsics, extrinsics, field layout accuracy, pre-season and per-event validation procedures |
| [VisionFilter Architecture](doc/VISION_TESTS.md) | How observations are scored and filtered — weighted geometric mean, velocity consistency, cross-camera correlation boost |
| [Vision Filter Tuning](doc/VISION_FILTER_TUNING.md) | Why `minScore = 0.6` and `velocityUncertainScore = 0.7`, how to check the score distribution in logs |

### Autonomous

| Doc | What it covers |
|-----|---------------|
| [Improving Trajectory Tracking](doc/TRAJECTORY_TRACKING_IMPROVEMENTS.md) | Where tracking error comes from and a tiered menu of strategies to reduce it |

---

## Requirements

- [WPILib 2027 beta 1](https://github.com/wpilibsuite/allwpilib/releases/tag/v2027.1-1.0-beta) (the installers are linked from the release page). It includes the Java 25 JDK and WPILib VS Code. [How to Contribute](doc/CONTRIBUTING.md) walks through the install.
- A Systemcore-based robot, or the desktop simulator

---

## Building

Use the Gradle wrapper — no separate Gradle installation needed.

Run these commands from a terminal inside WPILib VS Code, which points `JAVA_HOME` at the bundled JDK. From any other terminal, set `JAVA_HOME` first, as described in [AGENTS.md](AGENTS.md#toolchain). An older JDK fails with `invalid source release: 25`.

**Build (compile + check):**
```bash
./gradlew build
```

**Deploy to robot:**
```bash
./gradlew deploy
```

At a competition, deploy from an `event` branch. See [Event Branches](#event-branches).

**Run in simulation:**
```bash
./gradlew run
```

This runs headless. The robot is ready when the log shows `Robot program startup complete`. Stop it with Ctrl+C.

**Run in simulation with the sim GUI** (needed for the keyboard driver below): in WPILib VS Code, run **WPILib: Simulate Robot Code** and check **Sim GUI**. From a terminal, run `./gradlew build` once, then load the GUI extension:

```powershell
# Windows (PowerShell)
$env:HALSIM_EXTENSIONS = "$PWD\build\jni\release\halsim_gui.dll"
./gradlew run
```

```bash
# Linux (libhalsim_gui.so) or macOS (libhalsim_gui.dylib)
HALSIM_EXTENSIONS="$PWD/build/jni/release/libhalsim_gui.so" ./gradlew run
```

---

## Event Branches

At each competition, create a branch whose name starts with `event` (lowercase), such as `event-chesapeake`, and deploy from it:

```bash
git switch -c event-chesapeake
./gradlew deploy
```

On these branches, each deploy first commits all working changes with the message `Update at '<date and time>'`. On any other branch, a deploy commits nothing.

This does three things for us:

- **No lost changes.** Quick edits in the pits are saved, even when nobody has time to commit them.
- **Logs match code.** The robot records its git commit in every log (`GitSHA`). The automatic commit happens before the build reads that value, so you can find the exact code that ran in a match.
- **Easy recovery.** If a change makes the robot worse, you can go back to the version from an earlier match.

Keep in mind:

- The commit includes every new file that Git does not ignore, so keep personal files out of the project folder.
- The commits stay on that laptop until you push them. Push when you have internet access, and before you change laptops.
- After the event, open a pull request to bring the changes worth keeping back to the main development branch.

The task is `eventDeploy` in [build.gradle](build.gradle). It comes from the [AdvantageKit template](https://docs.advantagekit.org/getting-started/installation/version-control).

---

## Code Formatting

This project uses [Spotless](https://github.com/diffplug/spotless) with Google Java Format. Formatting is applied automatically on every build.

**Apply formatting manually:**
```bash
./gradlew spotlessApply
```

**Check formatting without modifying files:**
```bash
./gradlew spotlessCheck
```

---

## AdvantageScope Custom Assets

The `ascope-assets/` directory contains custom robot models and camera configurations for [AdvantageScope](https://github.com/Mechanical-Advantage/AdvantageScope).

**To enable them in AdvantageScope:**

1. Open AdvantageScope.
2. Go to **Help → Show App Directory** (or press `Cmd/Ctrl+Shift+.`).
3. In your AdvantageScope settings (or via **File → Preferences**), set the **Custom Assets** folder to the `ascope-assets/` directory in this repository.
   - Example path: `/path/to/Biocore/ascope-assets`
4. Restart AdvantageScope. The robot model and camera views will appear in the 3D field viewer.

---

## Controllers

`ControllerSelector` picks each controller's bindings by looking for a piece of text in the name that the Driver Station reports. Upper and lower case do not matter. A controller with no match gets no bindings. The Driver Station can rename a controller, so keep the matching text in any new name.

| Controller | Text to match | Reported name | Basis | Used as |
|---|---|---|---|---|
| Xbox One Elite 2 | `XBOX` | `Xbox One Elite 2 Controller` | Measured: FIRST Driver Station alpha 8 | Driver or operator |
| RadioMaster Zorro | `Zorro` | Contains `Zorro` | Derived: EdgeTX source. Measured on the 2025 NI Driver Station | Driver |
| RadioMaster TX16S | `TX16S` | Contains `TX16S` | Derived: EdgeTX source | No bindings |

The numbers below are the raw axes and buttons that the bindings read, counted from 0:

| Controller | Axes | Buttons |
|---|---|---|
| Xbox | 0 left X, 1 left Y, 2 right X, 3 right Y, 4 left trigger, 5 right trigger | 1 B, 9 left bumper |
| Zorro | 0 left X, 1 left Y, 4 right X, 5 right Y | 4 switch E up, 6 button G |

The Zorro sends its channels 1 to 8 as axes 0 to 7 and channels 9 to 32 as buttons 0 to 23. The model selected on the radio decides which stick or switch drives each channel, so a different model can change this table.

---

## Utility Controls

### Align Encoders

Resets the swerve drive absolute encoders. This can be triggered while the robot is disabled.

1. Open [Glass](https://docs.wpilib.org/en/stable/docs/software/dashboards/glass/index.html).
2. Go to **NetworkTables → Triggers → Align Encoders**.
3. Toggle the value to `true`.

---

## Simulation

### Keyboard Driver

When running in simulation with the sim GUI, a keyboard (`Keyboard 0`) can be used as a driver controller. WASD controls translation and axis 2 controls rotation. Z resets heading.

**Configuring rotation (axis 2) for left/right arrow keys:**

> **Note:** These settings are not persistent and must be re-applied each time the simulator is opened.

1. Open the sim Driver Station.
2. Go to **DS → Keyboard 0 settings**.
3. Update the axis 2 bindings:

| Setting | Default | Change to |
|---|---|---|
| Increase key | `e` | Right arrow |
| Decrease key | `r` | Left arrow |
| Key rate | `0.01` | `0.050` |
| Decay rate | `0` | `0.050` |
| Max absolute value | `1.0` | `1.0` |

---

## Credits and Licensing

This project is licensed under the [BSD 3-Clause License](LICENSE). See individual source files for copyright holders.

### Triple Helix Robotics (FRC Team 2363)

The robot-specific subsystems and supporting utilities are original work by Triple Helix Robotics, copyright 2025-2026.

### AdvantageKit — Littleton Robotics (FRC 6328)

The swerve drive subsystem, I/O architecture, and logging infrastructure are based on the [AdvantageKit TalonFX Swerve template](https://github.com/Mechanical-Advantage/AdvantageKit/tree/main/template_projects/sources/talonfx_swerve) by Littleton Robotics (FRC 6328 "Mechanical Advantage"), and have been substantially modified. AdvantageKit is licensed under BSD 3-Clause; see [LICENSE](LICENSE).

### WPILib

This project uses [WPILib](https://docs.wpilib.org), the standard FRC robot programming library maintained by FIRST and WPILib contributors, licensed under BSD; see [WPILib-License.md](WPILib-License.md).
