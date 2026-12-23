# Team 9520 Simulator: User Guide

This guide explains how to set up the simulator, start it, and use it with this
robot code (the 2026-27 swerve base). You don't need to know the robot code to
follow it.

> The simulator was built for last season's robot and then cut down to fit this
> code: a swerve drivetrain, the Mini PC / Jetson vision and the depth-camera
> autonomy. Some parts of the screen are greyed out and marked **Unavailable**. Those parts wait until the robot gets
> the code they need. See [What is unavailable and why](#9-what-is-unavailable-and-why).

---

## Contents

1. [What the simulator does](#1-what-the-simulator-does)
2. [One-time setup](#2-one-time-setup)
3. [Starting and stopping](#3-starting-and-stopping)
4. [A tour of the screen](#4-a-tour-of-the-screen)
5. [Things to try](#5-things-to-try)
6. [Making PathPlanner paths and autos](#6-making-pathplanner-paths-and-autos)
7. [Driving with the keyboard or a controller](#7-driving-with-the-keyboard-or-a-controller)
8. [Adding your own hand-coded auto](#8-adding-your-own-hand-coded-auto)
9. [What is unavailable and why](#9-what-is-unavailable-and-why)
10. [Checking that everything works](#10-checking-that-everything-works)
11. [Troubleshooting](#11-troubleshooting)
12. [Rules for changing the code](#12-rules-for-changing-the-code)

---

## 1. What the simulator does

The simulator runs **the real robot program** on your laptop instead of on the
robot. The laptop pretends to be the motors and the gyro. A web page shows a
top-down view of the field with the robot driving on it.

You will always see two robots on the field:

- **Truth** (solid robot, green outline): where the robot *really* is.
- **Estimate** (dashed cyan outline): where the robot's program *thinks* it is.

On a real robot the two slowly drift apart, because wheels slip and the gyro
isn't perfect. The simulator shows both at once, so you can see how far off the
robot's belief gets and why.

---

## 2. One-time setup

Do this once per laptop.

### 2.1 Install the tools

| Tool | Why | Where |
|---|---|---|
| **WPILib 2027** | Gives you Java 25, Gradle support and WPILib VS Code | [docs.wpilib.org](https://docs.wpilib.org) → Zero to Robot → WPILib Installation |
| **Node.js 20 LTS or newer** | Runs the web page | [nodejs.org](https://nodejs.org) |
| **Git** | To get the code | Already on Mac. On Windows, [Git for Windows](https://git-scm.com) (also gives you *Git Bash*, used below) |

You don't need to install Java separately. The start script finds the Java that
comes with WPILib (`~/wpilib/2027/jdk/25`).

To check Node, open a terminal and run `node -v`. It should print `v20` or higher.

### 2.2 Get the code

Clone the repository and switch to the swerve branch:

```bash
git clone <repository URL>
cd "9520 java base code 26-27"
git checkout 9520-Java-26-27-Swerve-Code
```

The folder name has spaces, so always put quotes around it in the terminal.

### 2.3 First build (needs internet)

The first time, Gradle downloads WPILib and the CTRE Phoenix libraries, and npm
downloads the web page's libraries. Connect to the internet for this step:

```bash
./gradlew build          # Windows: gradlew.bat build
cd sim-ui
npm install
```

`./gradlew build` should end with `BUILD SUCCESSFUL`. After this, the simulator
also works offline.

### 2.4 Open the project in VS Code (optional)

Open the **project folder** (`9520 java base code 26-27`, not `sim-ui`) in
**WPILib VS Code**. The WPILib commands (Build, Simulate, Deploy) then work as normal.

---

## 3. Starting and stopping

### Mac or Linux (one command)

From the project folder:

```bash
sim-ui/sim.sh              # robot sim + web page, with the WPILib sim window
sim-ui/sim.sh --headless   # same, without the WPILib sim window
```

Wait until the terminal shows both of these lines:

```
➜  Local:   http://localhost:5173/
[Sim] SimManager ready — open the web UI at http://localhost:5173
```

Then open **http://localhost:5173** in Chrome, Edge or Firefox.

Use the plain `sim-ui/sim.sh` (with the WPILib window) if you want to drive with
the keyboard or a controller. Use `--headless` if you only use the web page.

### Windows

The script also runs in **Git Bash**: `sim-ui/sim.sh`. If you'd rather not use
Git Bash, start the two halves in two terminals:

```bash
# Terminal 1, in the project folder
gradlew.bat simulateJava

# Terminal 2, in the sim-ui folder
npm run dev
```

In WPILib VS Code you can also start terminal 1 with **WPILib: Simulate Robot
Code** (choose *Sim GUI*).

### Stopping

Press **Ctrl+C** in the terminal. With the script, that stops both halves. If you
started them separately, stop each one.

### Viewing another laptop's sim

If the sim runs on a teammate's laptop on the same network, open
`http://localhost:5173/?robot=<their IP address>` on yours (you still need to run
`npm run dev` in `sim-ui` yourself).

### Messages you can ignore

- Phoenix messages about "simulation" or license on startup.
- `Joystick Button/Axis ... missing` warnings when no controller is plugged in.

---

## 4. A tour of the screen

### Top bar

- **Plan / Run** tabs. Most of your time is in **Run**.
- **Field**: the 2026 game field (AndyMark or Welded build), or **B8 practice**:
  our 15 × 11 ft practice space, drawn with a 1 ft grid. The robot sim switches
  with you, and the robot is placed at that field's start spot.
- **● robot sim connected** (green): the web page is talking to the robot program.
  If it says *not running*, start the sim (section 3).

### Run tab: top row

| Control | What it does |
|---|---|
| Mode pill | `DISABLED`, `AUTO`, `TELEOP` or `PAUSED` |
| **Auto / Path / Hand-coded** | What kind of routine to play: a PathPlanner auto (`.auto`), a single path (`.path`), or an auto written in Java |
| Name list | Which one. Examples to start with: **Example Auto**, **Example Path**, **Drive Forward (5 s)** |
| **Blue / Red** | Alliance |
| **▶ Play** | Builds the auto fresh from the files, puts the robot on the start pose, enables autonomous, and stops after 20 s, like a match |
| **⟲ Reset** | Stops and puts the robot on the start pose |
| **■ Stop** | Stops everything and disables the robot |
| **⏸ Pause / ▶ Resume / ⏭ 20 ms** | Freezes robot time, then steps one 20 ms robot loop at a time |

### Run tab: second row

| Control | What it does |
|---|---|
| **Place robot** | Click on the field to move the robot; drag to aim it (snaps to 15°, hold **Shift** for any angle). Moves both truth and estimate. |
| **Kidnap** | Moves only the **truth**. The robot program is not told, like someone bumping the robot. |
| **Sync truth** | Snaps the truth back onto the estimate and clears drift |
| **Test: square** | Drives a 2 m square at 1.5 m/s on its own (no controller needed) |
| **Test: spin** | Spins two turns in place |
| **Clear traces** | Wipes the lines the robots leave behind |

### The field

| You see | Meaning |
|---|---|
| Solid robot, green outline + green line | **Truth**: where the robot really is |
| Dashed cyan outline + cyan line | **Estimate**: where the program thinks it is |
| **Purple line** | **Plan**: the path file(s). Thicker while that path is being followed |
| **Orange outline** | **Setpoint**: where the path follower wants the robot *right now* |
| Small orange arrows on the wheels | Each swerve module's direction and speed |
| Black bars with numbers | AprilTags (2026 field only) |
| Green / blue / purple wedges | What each camera sees: Mini PC tag cameras (green), Jetson tag camera (blue), depth camera (purple). Dashed lines go to the tags a camera sees |
| Small green circle with a tick | The robot pose a tag camera just reported (the robot code blends it into the estimate) |
| Yellow dots | Game pieces (the truth; the robot only knows about the ones its depth camera has seen) |
| Grey squares | Other robots. Only the depth camera can see them |
| Dashed coloured boxes | Obstacles the **robot code** knows about, coloured by collision risk: green = safe, amber, red = about to hit. A pink arrow = it is moving |
| Dashed yellow rings | Pieces the robot code remembers; bigger ring = more pieces around it |
| Orange crosshair + circle | The piece the collect auto is going for, and the middle of its cluster |
| Dashed light-blue line | The route the collect auto is following around the obstacles it knows |
| Grey → coloured arrow from the robot | Avoidance: the velocity asked for (grey) and the one actually driven (coloured by risk) |

### The chart under the field

Shows the **localization error** (estimate vs truth) over time. During a ▶ Play run
it records the run and also shows the **tracking error** (setpoint vs estimate).
Click or drag on the chart to **scrub** back through it (it says REPLAY).
**● Live** goes back to live.

- **Tracking error** big: the path follower can't keep up. The path is too fast
  or too sharp, or the robot needs tuning.
- **Localization error** big: the robot doesn't know where it is (drift,
  placement error).

### Side panels (right)

- **Layers**: turn things on the field on and off.
- **Run / Last run**: results of the last Play.
- **Simulator features**: what works with this code (✓) and what is unavailable (✕), with what each one needs.
- **Cameras**: the Mini PC tag cameras, the Jetson tag camera (off by default) and the
  Jetson depth camera. Each can be turned off, made noisier or slower, lose frames,
  or be mounted slightly wrong (mount error) to see what that does to the robot.
- **Game pieces & other robots**: set up the field for the depth-camera autonomy, plus
  the counters (collected, collisions, closest approach) and what the autonomy is doing.
- **Fuel**, **Mechanisms**: greyed out, unavailable.
- **Placement error**: how far from where it should be the robot is "set down" when you press Play.
- **Localization now**: current position and heading error.
- **Drift**: how imperfect the wheels and gyro are (see below).
- **Robot**: robot size used by the sim.

### Drift settings

| Setting | What it pretends |
|---|---|
| Wheel scale error | Worn wheels: they report more distance than the robot really travels |
| Random slip | Small random slips that add up as the robot drives |
| Hard-accel slip | Extra slip when accelerating hard |
| Gyro bias drift | The gyro's heading creeps slowly while enabled |
| Gyro scale error | The gyro's heading is slightly wrong when spinning |

Presets: **Ideal** (no drift), **Well-tuned**, **Worn wheels**, **Rough match**.
The **Random seed** makes the random parts repeat: same seed = same run, so you
can compare two runs fairly.

### Plan tab

A PathPlanner-style editor for drawing paths and building autos. See
[section 6](#6-making-pathplanner-paths-and-autos).

---

## 5. Things to try

### A perfect robot vs a real robot

1. Drift → **Ideal**. Press **Sync truth**, then **Test: square**.
   The truth and estimate stay exactly on top of each other.
2. Drift → **Worn wheels**. **Sync truth**, **Clear traces**, **Test: square** again.
   The green and cyan lines split apart. Read the error under *Localization now*.

### The robot gets bumped

1. Press **Kidnap** and click somewhere near the robot.
2. Only the solid robot moves. The robot program still believes the old spot.
3. Within a second the Mini PC cameras see AprilTags from the new spot and the
   dashed estimate jumps back onto the truth (green circles = the poses they report).
4. Turn the **Mini PC** camera off and kidnap again: now nothing corrects it. Press
   **Sync truth** to fix it. Facing away from all tags has the same effect.

### Spinning and the gyro

Drift → set **Gyro scale error** high, then **Test: spin**. Watch the heading error
under *Localization now* grow with every turn.

### Play an auto like in a match

1. Choose **Auto** → **Example Auto**, alliance **Blue**.
2. Press **▶ Play**. The robot jumps to the start of the path, the mode pill shows
   `AUTO` and the clock counts 20 s. It drives out, waits 1 s, and drives back.
3. Switch to **Red** and play again: the same auto, turned around for the red side.
4. Afterwards, scrub through the chart to look back at the run. *Last run* shows
   the biggest errors and when the auto finished.

The hand-coded **Drive Forward (5 s)** auto (under **Hand-coded**) runs the same way.

> **Known issue:** *Drive Forward (5 s)* currently doesn't move the robot. It asks
> for 0.5 m/s, but the drive request in `RobotContainer` has a 10% deadband
> (0.54 m/s), so 0.5 m/s is treated as zero. The real robot would do the same.
> The simulator caught this before the robot did.

### Set the robot down slightly wrong

1. **Placement error** → **Random (±10 cm)**.
2. **▶ Play** *Example Auto*. The robot program thinks it starts exactly on the
   path, but the truth starts a few centimeters off. With the cameras off, the error
   stays for the whole auto: the path is driven perfectly, in the wrong place. With
   the Mini PC on, the error shrinks as soon as the cameras see tags.

### FUEL on the field

**FUEL sim** (in **Game pieces (FUEL) & other robots**, on by default) stages the
504 match FUEL: 408 in the NEUTRAL ZONE, 24 in each DEPOT and 24 in each OUTPOST
CHUTE. The balls roll, bounce off the walls, HUBs, TOWERs and OUTPOSTs, and are
pushed by our robot and the other robots. They roll over BUMPs and under TRENCHes.
**Restage FUEL** puts them back. **Blue chute** / **Red chute** let that OUTPOST's
FUEL roll out. Turning FUEL sim off clears the field; pieces you add then lie still
and robots drive through them.

There is no shooter and no intake. Only the **Pickup stand-in** toggle takes balls
off the floor (any ball touching the strip in front of the bumper). With it off,
the robot just pushes FUEL around.

### Collect game pieces with the depth camera

1. In **Game pieces (FUEL) & other robots** press **Test setup**. The floor is
   cleared (match FUEL too), and the robot is put in the neutral zone with one
   piece close by, a cluster of six farther away, and two other robots parked in the way.
2. Run tab → **Hand-coded** → **Collect Game Pieces (vision)** → **▶ Play**.
3. Watch it: it turns to look around (*scan*), picks the piece worth the most
   (crowded areas beat single pieces unless they are much farther), plans a route
   (light-blue line) around the robots it has seen and drives its intake over the
   pieces. **Collected** counts what the pickup stand-in took.
4. Tick **Other robots patrol** and play again. The autonomy now also has to dodge
   robots that move. The only depth camera is at the front, so a robot that drives into it
   from the side or behind can still hit it (the **Collisions** counter).
5. **Scatter pieces** for random clusters, **+ Piece** / **+ Robot** to place your
   own (click on the field; drag to aim a robot).

Avoidance only runs in autonomous. PathPlanner autos get it too: their paths bend
around obstacles the depth camera sees, and the robot slows or stops when it can't.

### Freeze time

During a run or a test drive, press **⏸ Pause**, then **⏭ 20 ms** a few times. Each
press moves the code, the physics and the timers forward exactly one robot loop.
**▶ Resume** continues without the robot jumping.

### The practice room

Switch **Field** to **B8 practice**. The robot is placed in the middle of the
15 × 11 ft room facing +X (along the 15 ft side). There are no AprilTags or
obstacles there yet. Use it for driving practice (section 7).

### A path that is too fast

1. In the Plan tab, open **Example Path** and raise its max velocity and acceleration
   (Constraints panel) a lot. Save.
2. Play it. Watch the orange setpoint run ahead of the robot and the tracking
   error grow on the chart.

---

## 6. Making PathPlanner paths and autos

The **Plan** tab edits the project's real PathPlanner files in
`src/main/deploy/pathplanner/` (`paths/*.path`, `autos/*.auto`, `settings.json`).
The PathPlanner desktop app opens the same files, and the robot code runs them
with PathPlannerLib, so whatever you make here is what the robot drives.

### Make a path

1. Plan tab → **＋** next to **Paths**, and give it a name.
2. Shape it on the field:

   | On the field | How to use it |
   |---|---|
   | Purple curve, numbered circles | The path and its waypoints (green = start, orange = end). Drag a waypoint to move it. |
   | Small dots on lines | Bézier handles of the selected waypoint: drag to bend the curve. Shift-drag breaks the smooth tangent. |
   | Purple robot outlines at start/end | Start and end pose. Drag the small circle in front of each outline to set the heading. |
   | Dashed outlines along the path | Rotation targets (heading at a point along the path). |
   | ◆ Orange diamonds | Event markers: a named command that runs **while driving** |
   | ▼ / ▲ triangles with "m/s" | **Speed markers**: from that point on, the max speed is this |
   | ⏸ Red squares with "3 s" | **Stop & wait**: stop there, wait, then drive on (Save splits the path there) |
   | Faint outlines | The robot's footprint. **Red dots** mean the bumpers would hit a wall or field element. |

3. **＋ Waypoint** adds waypoints at the end; *Insert after* and *Delete* are in the
   Waypoints panel on the right.
4. **Save** (Ctrl/Cmd+S). Undo / redo: Ctrl/Cmd+Z, Shift+Ctrl/Cmd+Z.
5. **◷ Preview** shows the timing. With the sim running, PathPlannerLib itself times
   it (the same code as the robot). A ghost robot drives it and a chart shows the speed.
6. **▶ Run this** saves, switches to the Run tab and plays it through the robot code.

Edits are picked up on the next ▶ Play; you don't need to restart the sim.

### Make an auto

1. **＋** next to **Autos**, and give it a name.
2. Add steps on the right:
   - **path**: drive one of your paths,
   - **wait**: wait a number of seconds,
   - **named**: run a named command (none exist yet; see below).
3. Steps can be grouped: *sequential* (one after another), *parallel* (all at once
   until all finish), *race* (until any finishes), *deadline* (until the first finishes).
4. Save, then **▶ Run this**, or pick it in the Run tab under **Auto**.

### Robot settings

**⚙ Robot settings** (bottom of the file list) edits `settings.json`: mass, moment of
inertia, wheel friction, gearing, max speed. PathPlanner uses these to time paths.
Mass (52 kg), MOI (5.5 kg·m²) and wheel friction (1.2) are guesses: **measure the
robot** and put in the real numbers. Wheel size, gearing, module positions and max
speed come from `TunerConstants`.

### Named commands

A named command is a robot action that PathPlanner can call by name (for example
"IntakeOn"). This robot is only a drivetrain, so **none are registered yet**, and the
named-command lists in the Plan tab are empty. When a mechanism is added, register
its commands in `RobotContainer.registerNamedCommands()`:

```java
registerNamed("IntakeOn", Commands.runOnce(() -> intake.start(), intake));
```

Event markers run *while the path drives*, so they must not use the drivetrain.
Drivetrain commands go in an auto as a step instead.

### Running your autos on the real robot

Every `.auto` file shows up on the dashboard's **Auto Chooser** (Elastic or
Shuffleboard) as **PP: \<name\>**, next to the hand-coded autos. The default is
still *Drive Forward (5 s)*. Deploy the code (`./gradlew deploy`) so the new
files go to the robot, pick the auto in the chooser, then run autonomous.
Test new autos at low speed first, with someone ready to disable.

### Backups

The first time a file is overwritten or deleted, a copy goes to
`sim-ui/.sim-backup/` (never deployed to the robot). Save splits for Stop & wait
can't be undone with Ctrl+Z; use the backups.

---

## 7. Driving with the keyboard or a controller

1. Start with the WPILib window: `sim-ui/sim.sh` (not `--headless`).
2. In the WPILib **Sim GUI** window, drag **Keyboard 0** (or your plugged-in
   Xbox controller) from *System Joysticks* onto **Joystick[0]**.
3. Set **Robot State** to **Teleoperated**.
4. Drive. The web page's Run tab shows the robot moving.

The controls are the same as on the real robot (`RobotContainer`):

| Xbox control | Does |
|---|---|
| Left stick | Drive (field-centric) |
| Right stick left/right | Turn |
| A (hold) | Brake (wheels in an X) |
| B (hold) | Point the wheels in the left-stick direction |
| Left bumper | Reset field-centric heading |
| Back/Start + X/Y | SysId routines (don't use in the sim) |

A real Xbox controller is easiest. With **Keyboard 0**, check which keys are mapped
to which axes in the Sim GUI's keyboard settings; turning uses the right-stick X
axis (axis 4), which you may need to map to keys there.

---

## 8. Adding your own hand-coded auto

Hand-coded autos are written in Java in `src/main/java/frc/robot/RobotContainer.java`.
To make a new one show up in the simulator's **Hand-coded** list:

1. Write a method that returns the command, next to `driveForwardAuto()`:

   ```java
   private Command spinAuto() {
       return drivetrain.applyRequest(() ->
           drive.withVelocityX(0).withVelocityY(0).withRotationalRate(Math.PI))
           .withTimeout(2.0);
   }
   ```

2. Register it in the constructor, under the existing line:

   ```java
   m_handCodedAutos.put("Drive Forward (5 s)", this::driveForwardAuto);
   m_handCodedAutos.put("Spin (2 s)", this::spinAuto);
   ```

3. Stop and restart the simulator (Java changes need a restart).
4. Run tab → **Hand-coded** → pick **Spin (2 s)** → **▶ Play**.

Hand-coded autos start wherever the robot is, so use **Place robot** first.

Remember the deadband: the `drive` request ignores speeds below 10% of max speed
(0.54 m/s) and turn rates below 10% of max turn rate.

---

## 9. What is unavailable and why

The simulator can do much more than this robot code can use yet. Those parts are
kept on screen, greyed out with an **Unavailable** label, and listed in the
**Simulator features** panel.

| Part | Unavailable because the robot code has no… | What it will do once added |
|---|---|---|
| **Mechanisms** (shooter, feeder, intake, arm, climbers) | Mechanism subsystems | Motor physics and gauges |
| **FUEL scoring** | Shooter and intake | Shots into the HUB, scoring, the real intake (FUEL on the field already works) |

When one of these gets added to the robot code, the matching simulator part can be
copied back from last season's repo (`FRC-25-26-code-for-9520`, folder
`.../src/main/java/frc/robot/sim/`). The "Needs" line in the panel lists the
classes. Then add the feature's name to `SimManager.FEATURES` in
`sim-ui/java/frc/robot/sim/SimManager.java` and it stops being greyed out.

---

## 10. Checking that everything works

With the sim running, open a second terminal in `sim-ui/` and run:

| Command | Checks | Good result |
|---|---|---|
| `node scripts/nt-smoke.ts` | The web page can see the robot | Prints a list of `/Sim/...` values, `connected: true` |
| `node scripts/pause-test.ts` | Pause / step / resume | `time frozen: true`, `pose frozen: true`, `loc err 0.00 cm` |
| `node scripts/drift-test.ts ideal 1` | Truth matches estimate with no drift | `loc err 0.0 cm` |
| `node scripts/drift-test.ts worn 1` | Drift works | a few cm of error |
| `node scripts/play-test.ts` | ▶ Play of *Drive Forward (5 s)* | `state=finished elapsed=20.00` |
| `node scripts/play-test.ts 0 "Example Auto"` | ▶ Play of a PathPlanner auto | `commandEnd` about 6 s, tracking error a few cm |
| `node scripts/preview-test.ts` | Exact ◷ Preview from PathPlannerLib | `total time 2.53 s` for *Example Path* |
| `node scripts/run-control-test.ts` | Play twice, a failed build, Stop, 300 teleports | `All checks passed` |
| `node scripts/stop-test.ts` | ■ Stop during a test drive, a path, and while paused | `All checks passed` |
| `node scripts/vision-test.ts` | The Mini PC cameras correct a kidnapped robot | `final localization error` about 1–2 cm `(corrected)`; with `0` (cameras off) it stays about 57 cm |
| `node scripts/autonomy-test.ts` | *Collect Game Pieces (vision)* around two parked robots | `collected=6` or `7`, `collisions=0` |
| `node scripts/autonomy-test.ts 1` | The same with the other robots patrolling | usually `collected=7`; a collision now and then (robots driving into it from where the camera can't see) |

The Java unit tests run with `./gradlew test` in the project folder.

---

## 11. Troubleshooting

| Problem | Fix |
|---|---|
| `Java 25 not found` | Install WPILib 2027, or set `JAVA_HOME` to its JDK (`~/wpilib/2027/jdk/25`) |
| `Node.js not found` | Install Node.js 20+ and open a new terminal |
| `Port 5173 is in use` | Another copy of the web page is running. Stop it (Ctrl+C in its terminal), or close other terminals running `npm run dev` |
| Web page says **robot sim not running** | The robot half isn't started yet, or it crashed. Look at the terminal for errors. The first start can take a minute while Gradle builds. |
| Script stops with `Robot sim exited` | The robot code didn't compile or crashed. Read the error above that line, or run `./gradlew build` to see it |
| First build fails offline | The first build must download libraries. Connect to the internet and run `./gradlew build` once |
| `Permission denied: sim-ui/sim.sh` | Run `chmod +x sim-ui/sim.sh` |
| Robot doesn't move on ▶ Play of *Drive Forward (5 s)* | See the known issue in section 5 (deadband) |
| Robot doesn't move with the keyboard | Use the version with the WPILib window, drag the keyboard onto Joystick[0], and set Robot State to *Teleoperated* |
| `Could not build: ... does not exist` | The path or auto file isn't there (renamed or deleted). Pick it again from the list |
| Paths list is empty | Start the sim, or the web page; the list comes from `src/main/deploy/pathplanner` |
| Preview says *approximate* | The robot sim isn't running; start it for the exact PathPlannerLib timing |
| A PathPlanner auto doesn't show in the robot's Auto Chooser | The chooser is built when the robot code starts: deploy again / restart the sim after adding files |
| **robot sim on 2026** warning on B8 | The sim hasn't switched fields yet. Wait a second, or pick the field again |
| Robot appears in a strange place | Press **Place robot** and put it back, or switch fields to reset it |
| Robot jumps after a pause | The sim-clock change in `CommandSwerveDrivetrain.startSimThread()` was lost (for example after regenerating the file in Tuner X). See section 11 |
| Page looks broken after pulling new code | Run `npm install` in `sim-ui` again, then reload the page |

---

## 12. Rules for changing the code

- **The simulator never runs on the real robot.** `Robot.java` only creates it when
  running in simulation. Keep it that way.
- **PathPlanner on the drivetrain:** `configureAutoBuilder()` in `CommandSwerveDrivetrain`
  sets up path following (translation P = 10, rotation P = 7). Those gains were not
  tuned on this robot; tune them on the real robot.
- **Tuner X regeneration:** if `CommandSwerveDrivetrain.java` is regenerated by
  CTRE Tuner X, two simulator additions are lost and must be put back (the comment
  at the top of the file lists them): the sim thread using `Timer.getMonotonicTimestamp()`
  with a 20 ms clamp, and the `registerTelemetry` override with `addTelemetryListener`.
  Without them, pause breaks and the truth robot stops moving.
- **Measure the robot:** the frame size in
  `sim-ui/java/frc/robot/sim/SimRobotConstants.java` (26 × 26 in) is a guess.
  Replace it with the real numbers.
- More technical details (folder layout, every robot code change) are in
  [README.md](README.md).
