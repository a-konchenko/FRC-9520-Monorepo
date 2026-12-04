# Team 9520 Simulator (sim-ui)

Everything for the simulator lives in this one folder. It runs the **real robot
code** on a laptop and shows where the robot *thinks* it is (Estimate) versus where
it *really* is (Truth), on the 2026 field or the B8 practice space.

It was copied from the 2025-26 robot repo (`FRC-25-26-code-for-9520`) and cut down
to match this robot code, which is a CTRE Tuner X swerve base only. Parts that need
robot code this project doesn't have yet are **kept in the UI but greyed out and
marked "Unavailable"** (see the table below).

> **Students: start with the [User Guide](USER_GUIDE.md)** — setup, starting the sim, and how to use every part of the screen.

## Run it

Needs WPILib 2026 (gives Java 17) and Node.js 20+.

```bash
sim-ui/sim.sh              # robot sim (with WPILib sim GUI) + web UI
sim-ui/sim.sh --headless   # same, no WPILib GUI window
```

Open **http://localhost:5173**. `Ctrl+C` stops both. To view a sim running on another
laptop: `http://localhost:5173/?robot=<ip>`.

The two halves separately: `./gradlew simulateJava` in the project root, and
`npm install && npm run dev` in `sim-ui/`.

## What works / what is unavailable

| Part | Status | Needs (to turn it on) |
|---|---|---|
| Drivetrain sim: truth vs estimate, place / kidnap / sync truth, test square / spin | ✅ available | — |
| Drift model (wheel scale, slip, gyro bias/scale) | ✅ available | — |
| Pause / step 20 ms | ✅ available | — |
| Fields: 2026 REBUILT (AndyMark / Welded) and B8 practice space | ✅ available | — |
| Hand-coded autos (Run tab → Hand-coded → ▶ Play) | ✅ available | Add more in `RobotContainer` (`m_handCodedAutos.put(...)`) |
| PathPlanner autos & paths: create them in the Plan tab, ▶ Play them in the Run tab (Auto / Path), exact ◷ Preview, plan + setpoint layers | ✅ available | Named commands: none registered yet (drivetrain only); add them in `RobotContainer.registerNamedCommands()` |
| Cameras (Limelight 3/4, PhotonVision) | ⚠ unavailable | A vision subsystem (Limelight NT tables, PhotonLib cameras) and the `LimelightSim` / `PhotonSim` / `CameraGeometry` sim classes |
| Mechanisms (shooter, feeder, intake, arm, climbers) | ⚠ unavailable | Mechanism subsystems with CAN IDs, and the `MechanismSims` sim class |
| FUEL (504 game pieces, scoring, chutes, intake pickup) | ⚠ unavailable | A shooter + intake, and the `FuelSim` / `FieldFuel` sim classes |

The robot sim publishes what it supports as `/Sim/Features`
(`SimManager.FEATURES`); the UI catalog with the "needs" text is
`src/features.ts`. When you add one of the parts above, add its key to both.

## Folder layout

| Path | What |
|---|---|
| `src/` | Web UI (Vite + React + TypeScript), talks NetworkTables 4 to the robot sim on port 5810 |
| `server/deployFiles.ts` | Dev-server API the Plan tab uses to read/write `src/main/deploy/pathplanner` in this project (backups go to `sim-ui/.sim-backup/`) |
| `java/frc/robot/sim/` | Java sim layer (`frc.robot.sim`), compiled into the robot code by `build.gradle` (`sourceSets … srcDir 'sim-ui/java'`). Only created when `RobotBase.isSimulation()`; never runs on the roboRIO |
| `java-test/` | JUnit tests for the sim layer (run by `./gradlew test`) |
| `scripts/` | NT test scripts, run with `node` while the sim runs: `nt-smoke.ts`, `drift-test.ts`, `pause-test.ts`, `play-test.ts` (defaults to the hand-coded `Drive Forward (5 s)`), `preview-test.ts`, `run-control-test.ts`, `stop-test.ts`; `gen-field.mjs` regenerates `src/field/*.json` |
| `sim.sh` | Starts both halves |

## Robot code changes (outside this folder)

| File | Change | Effect on the real robot |
|---|---|---|
| `Robot.java` | Creates `SimManager` only in simulation; `simulationPeriodic()` calls `update()` | none |
| `RobotContainer.java` | `getHandCodedAutos()`, `setAutonomousOverride()` / `hasAutonomousOverride()`. The drive-forward auto moved into `driveForwardAuto()`; `getAutonomousCommand()` returns the sim's override if one is set | none (nothing sets an override on the robot) |
| `RobotContainer.java` | **Auto Chooser** on the dashboard: hand-coded autos + every `.auto` file as "PP: <name>"; `getAutonomousCommand()` returns the selection. `registerNamedCommands()` (empty for now) runs before any auto is built | **Yes**: the auto is now picked on the dashboard. The default is still *Drive Forward (5 s)* |
| `CommandSwerveDrivetrain.java` | `configureAutoBuilder()`: PathPlanner `AutoBuilder` with `PPHolonomicDriveController` (translation P = 10, rotation P = 7), `ApplyRobotSpeeds` with wheel force feedforwards, red-alliance flipping (rotational symmetry, AndyMark 2026 field size) | **Yes**: PathPlanner autos can drive the robot. PID gains are untuned |
| `vendordeps/PathplannerLib-2026.1.2.json` | PathPlannerLib | new library |
| `src/main/deploy/pathplanner/` | `settings.json` (robot config for PathPlannerLib; mass, MOI and wheel COF are placeholders TO MEASURE), `Example Path`, `Example Return`, `Example Auto` | deployed with the code |
| `subsystems/CommandSwerveDrivetrain.java` | `startSimThread()` uses `Timer.getFPGATimestamp()` and clamps steps to 20 ms (pause/step); `registerTelemetry` override + `addTelemetryListener` (truth model) | none (sim thread only runs in sim; no listener registered on the robot). **Re-apply both if Tuner X regenerates this file.** |
| `build.gradle` | Adds `sim-ui/java` and `sim-ui/java-test` as source folders; `-Pheadless` turns off the WPILib sim GUI | none |

## Placeholders: TO MEASURE

`java/frc/robot/sim/SimRobotConstants.java`: frame 26 × 26 in, bumpers 3.25 in. The
wheelbase (20 × 20 in) comes from `TunerConstants`.

Coordinates use the WPILib blue origin in meters (+X toward red, +Y left, CCW angles).
