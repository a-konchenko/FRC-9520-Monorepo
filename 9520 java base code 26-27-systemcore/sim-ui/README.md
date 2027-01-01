# Team 9520 Simulator (sim-ui)

Everything for the simulator lives in this one folder. It runs the **real robot
code** on a laptop and shows where the robot *thinks* it is (Estimate) versus where
it *really* is (Truth), on the 2026 field or the B8 practice space.

It was copied from the 2025-26 robot repo (`FRC-25-26-code-for-9520`) and cut down
to match this robot code: a CTRE Tuner X swerve base plus the coprocessor vision
(Systemcore AprilTag cameras, Jetson depth camera) and the depth-camera autonomy. Parts that
need robot code this project doesn't have yet are **kept in the UI but greyed out
and marked "Unavailable"** (see the table below).

> **Students: start with the [User Guide](USER_GUIDE.md)** — setup, starting the sim, and how to use every part of the screen.

## Run it

Needs WPILib 2027 (gives Java 25) and Node.js 20+.

```bash
sim-ui/sim.sh              # robot sim (with WPILib sim GUI) + web UI
sim-ui/sim.sh --headless   # same, no WPILib GUI window
```

Open **http://localhost:5173**. `Ctrl+C` stops both. To view a sim running on another
laptop: `http://localhost:5173/?robot=<ip>`.

The two halves separately: `./gradlew run` in the project root, and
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
| AprilTag cameras in the Systemcore's USB ports (four 100° cameras, one per corner, facing out). Limelight's own simulator (`LimelightSim`) publishes the real topics, so the robot's `SystemcoreVision` runs unchanged; noise, latency, dropped frames, mount error; cones, sightlines, reported poses | ✅ available | Camera mounts: `SystemcoreVision.CAMERAS` in the robot code (TO MEASURE) |
| Depth camera + autonomy: game pieces and other robots on the field, the Jetson depth camera at the front (`/JetsonVision/depth/...`, same format as the real one, with occlusion and the field walls), collision risk per obstacle, avoidance, the planned route, **Collect Game Pieces (vision)** auto; pickup and collision counters | ✅ available | — |
| Mechanisms (shooter, feeder, intake, arm, climbers) | ⚠ unavailable | Mechanism subsystems with CAN IDs, and the `MechanismSims` sim class |
| FUEL on the field: the 504 match FUEL staged (408 in the NEUTRAL ZONE, 24 per DEPOT, 24 per OUTPOST CHUTE), rolling, bouncing off HUBs / TOWERs / OUTPOSTs / walls and pushed by every robot's bumpers. The depth camera sees it. On/off switch, restage, chute release | ✅ available | No shooter or intake: balls only leave the floor through the "pickup stand-in" toggle |
| FUEL scoring (shots, HUB, the real intake) | ⚠ unavailable | A shooter + intake, and the `FuelSim` sim class |

The robot sim publishes what it supports as `/Sim/Features`
(`SimManager.FEATURES`); the UI catalog with the "needs" text is
`src/features.ts`. When you add one of the parts above, add its key to both.

## Folder layout

| Path | What |
|---|---|
| `src/` | Web UI (Vite + React + TypeScript), talks NetworkTables 4 to the robot sim on port 5810 |
| `server/deployFiles.ts` | Dev-server API the Plan tab uses to read/write `src/main/deploy/pathplanner` in this project (backups go to `sim-ui/.sim-backup/`) |
| `java/frc/robot/sim/` | Java sim layer (`frc.robot.sim`), compiled into the robot code by `build.gradle` (`sourceSets … srcDir 'sim-ui/java'`). Only created when `RobotBase.isSimulation()`; never runs on the real robot |
| `java-test/` | JUnit tests for the sim layer (run by `./gradlew test`) |
| `scripts/` | NT test scripts, run with `node` while the sim runs: `nt-smoke.ts`, `drift-test.ts`, `pause-test.ts`, `play-test.ts` (defaults to the hand-coded `Drive Forward (5 s)`), `preview-test.ts`, `run-control-test.ts`, `stop-test.ts`, `vision-test.ts` (kidnap → the Systemcore cameras correct it), `autonomy-test.ts [moving] [scenario] [name] [fuel physics]` (the collect auto around parked / patrolling robots); `gen-field.mjs` regenerates `src/field/*.json` |
| `sim.sh` | Starts both halves |

## Robot code changes (outside this folder)

| File | Change | Effect on the real robot |
|---|---|---|
| `Robot.java` | Creates `SimManager` only in simulation; `simulationPeriodic()` calls `update()` | none |
| `RobotContainer.java` | `getHandCodedAutos()`, `setAutonomousOverride()` / `hasAutonomousOverride()`. The drive-forward auto moved into `driveForwardAuto()`; `getAutonomousCommand()` returns the sim's override if one is set | none (nothing sets an override on the robot) |
| `RobotContainer.java` | **Auto Chooser** on the dashboard: hand-coded autos + every `.auto` file as "PP: <name>"; `getAutonomousCommand()` returns the selection. `registerNamedCommands()` (empty for now) runs before any auto is built | **Yes**: the auto is now picked on the dashboard. The default is still *Drive Forward (5 s)* |
| `CommandSwerveDrivetrain.java` | `configureAutoBuilder()`: PathPlanner `AutoBuilder` with `PPHolonomicDriveController` (translation P = 10, rotation P = 7), `ApplyRobotVelocity` with wheel force feedforwards, red-alliance flipping (rotational symmetry, AndyMark 2026 field size) | **Yes**: PathPlanner autos can drive the robot. PID gains are untuned |
| `vendordeps/` PathplannerLib | PathPlannerLib | new library |
| `src/main/deploy/pathplanner/` | `settings.json` (robot config for PathPlannerLib; mass, MOI and wheel COF are placeholders TO MEASURE), `Example Path`, `Example Return`, `Example Auto` | deployed with the code |
| `subsystems/CommandSwerveDrivetrain.java` | `startSimThread()` uses `Timer.getMonotonicTimestamp()` and clamps steps to 20 ms (pause/step); `registerTelemetry` override + `addTelemetryListener` (truth model) | none (sim thread only runs in sim; no listener registered on the robot). **Re-apply both if Tuner X regenerates this file.** |
| `build.gradle` | Adds `sim-ui/java` and `sim-ui/java-test` as source folders; `-Pheadless` turns off the WPILib sim GUI | none |
| `subsystems/SystemcoreVision.java`, `subsystems/JetsonDepthVision.java`, `autonomy/` | Vision + depth-camera autonomy (see the root README). The sim feeds them through NetworkTables only, like the real cameras and Jetson | **Yes**: this is robot code |
| `CommandSwerveDrivetrain.java` | `setPathSpeedFilter()`: PathPlanner's output goes through obstacle avoidance in auto | **Yes** |

## Placeholders: TO MEASURE

`java/frc/robot/sim/SimRobotConstants.java`: frame 26 × 26 in, bumpers 3.25 in, the
the depth camera mount, the tag cameras' lens (their mounts are in `SystemcoreVision.CAMERAS`) and the intake strip. The
wheelbase (20 × 20 in) comes from `TunerConstants`.

## Sim classes for the cameras

| Class | Publishes | Notes |
|---|---|---|
| `SystemcoreCameraSim` | `limelightsc0` to `limelightsc3` (one `LimelightSim` per USB port); `/Sim/Vision/{cams,camNames,visible,reported}` for the UI | Tag seen if inside the FOV and range and facing the camera; pose solved from noisy tag corners seen from the truth; mount error biases it like on the robot |
| `DepthCameraSim` | `/JetsonVision/depth/{pieces,obstacles,status}/...` | 30 fps, 2-D: pieces and robot sides in view and not hidden behind another robot; a ball right behind a nearer one is hidden unless the camera sees over it; at most 50 pieces (YOLO's max detections); walls too (the robot code filters them) |
| `FieldFuel` | (through `SimWorldObjects`) | The balls on the floor: rolling, ball–ball and wall / element bounces, pushed by robots, the CHUTEs. Unit-tested in `java-test/` |
| `SimWorldObjects` | `/Sim/World/{pieces,obstacles,stats,fuel}` | Pieces (a `FieldFuel`), the FUEL on/off switch and match staging, other robots (optionally patrolling), the pickup stand-in, collision count (bumper boxes overlap) |

The sim has no HUB / BUMP / TRENCH physics: robots drive through field elements, and
the depth camera doesn't see them. Keep test setups in the open (the **Test setup**
button uses the neutral zone).

Coordinates use the WPILib blue origin in meters (+X toward red, +Y left, CCW angles).
