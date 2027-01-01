# FRC 9520 — 2026-2027 Season Code (Systemcore)

Swerve robot code (Java, WPILib 2027, CTRE Phoenix 6, PathPlanner) plus our
vision system: AprilTag cameras in the Systemcore's USB ports, and an optional Jetson
that finds game pieces and obstacles and sends them to the robot over NetworkTables.

This page walks you through setting up everything from scratch. Each part has
its own README with more detail.

| Folder | What it is | Runs on |
|---|---|---|
| `src/` | Robot code | Robot controller (Systemcore) |
| [`Jetson_Component/`](Jetson_Component/README.md) | Depth camera: game pieces (YOLO) + obstacle avoidance | Jetson Orin Nano |
| [`Vision-ui/`](Vision-ui/README.md) | Web app to set up, tune and calibrate the Jetson | Your laptop |
| `sim-ui/` | Browser simulator for the robot code | Your laptop |

---

## 1. Robot network

Every device on the robot uses a fixed address on the radio's network
(team 9520 → `10.95.20.x`):

| Device | Address | Ports |
|---|---|---|
| Radio | `10.95.20.1` | |
| Robot controller | `10.95.20.2` | NetworkTables `5810` |
| Jetson | `10.95.20.12` (static) | vision API `5800` |
| Driver laptop | DHCP from the radio | Vision-ui `5801` (local) |

The Jetson finds the robot by team number, so it connects as soon as the
robot is on. Nothing in the robot code needs its IP.

---

## 2. Laptop setup (everyone)

1. Install **WPILib 2027** (includes VS Code and Java):
   <https://docs.wpilib.org/en/stable/docs/zero-to-robot/step-2/wpilib-setup.html>
2. Install **Python 3.10+** (python.org or Homebrew) and **git**.
3. Clone the repo and open the folder in **WPILib VS Code**:
   ```bash
   git clone -b 9520-systemcore-java https://github.com/a-konchenko/FRC-9520-Monorepo
   ```
4. Build the robot code. In VS Code, run *WPILib: Build Robot Code*, or:
   ```bash
   ./gradlew build
   ```
5. **Optional, only for editing the Python vision code.** Create the Python
   environment so VS Code can check imports:
   ```bash
   python3 -m venv .venv-vision
   .venv-vision/bin/pip install -r Jetson_Component/requirements.txt opencv-python-headless
   ```
   Then in VS Code: `Cmd/Ctrl+Shift+P` → *Python: Select Interpreter* → `.venv-vision`.
   On a laptop, VS Code will still say `pyzed`, `pyorbbecsdk` and `pyrealsense2`
   can't be found. That's expected: those camera SDKs only exist on the Jetson.

### Deploying robot code

Connect to the robot (USB, Ethernet or the robot's Wi-Fi), then run
*WPILib: Deploy Robot Code*, or:

```bash
./gradlew deploy
```

---

## 3. AprilTag cameras (Systemcore USB ports)

The cameras plug straight into the Systemcore, which runs Limelight's vision software itself.
They correct the robot's estimated position, which PathPlanner drives by. The **USB port**
decides the camera's name, so cameras of the same model can't be mixed up, as long as each one
stays in its port. More on the software:
[LimelightVision.md](https://github.com/REVrobotics/SystemCoreTesting/blob/main/LimelightVision.md).

1. **Update the Systemcore's OS** to Beta 14 or newer. On its web page → **Cameras**, every
   plugged-in camera should show a live picture.
2. **Find out which port is which:** cover one camera at a time. Label the ports and cables.
3. On the web page, set each camera's pipeline to **AprilTags**. Calibrate any camera that shows
   a red banner.
4. **Measure each camera** from the robot's center on the floor to the lens: forward, left and up
   in meters, and its angles. Enter them in the `CAMERAS` table in
   [`SystemcoreVision`](src/main/java/frc/robot/subsystems/SystemcoreVision.java) (pitch is
   **positive when tilted up** there). Delete the lines of cameras you don't have.
5. Set **`kMountsMeasured = true`** in the same file and deploy. Until then the robot only
   displays the camera poses and doesn't use them.
6. **Check it with the robot disabled**, at a measured spot facing tags: in AdvantageScope, the
   poses in `/Telemetry/SystemcoreVision/<camera>/Field` should agree within about 10 cm. Also watch the
   Systemcore's CPU load and the Driver Station for loop overruns, since vision shares the processor.

The robot code sends its own field map to the cameras (2026 AndyMark field). If your field is the
Welded one, change it in `SystemcoreVision`, `CommandSwerveDrivetrain` and `JetsonDepthVision`.

---

## 4. Jetson setup (depth camera: game pieces + obstacles)

Do this once per Jetson. Full steps, camera drivers and the YOLO model guide:
[Jetson_Component/README.md](Jetson_Component/README.md). In short:

1. Flash **JetPack 6.x** onto the Orin Nano and finish first boot.
2. Set the static IP `10.95.20.12` (commands in the Jetson README).
3. Install your depth camera's driver/SDK (ZED X Mini or Studica, see the Jetson README).
4. Clone the repo and install the service:
   ```bash
   git clone -b 9520-systemcore-java https://github.com/a-konchenko/FRC-9520-Monorepo
   cd "FRC-9520-Monorepo/9520 java base code 26-27-systemcore/Jetson_Component"
   sudo ./scripts/install.sh
   ```
5. Install NVIDIA's CUDA build of PyTorch, then `ultralytics`, if the script tells you to.
6. Train a game-piece model and export it on the Jetson
   ([models/README.md](Jetson_Component/models/README.md)).
7. Check it: `journalctl -u jetson-vision -f` and <http://10.95.20.12:5800/api/status>.

---

## 5. Setting up the Jetson with Vision-ui

Run this on your laptop while it's on the robot network:

```bash
cd Vision-ui
python3 serve.py          # opens http://localhost:5801
```

Pick the Jetson in the **devices…** list next to *Connect*. It keeps its settings
after you close the page.

### First-time checklist

1. **Depth camera:** set the camera type (`zed` for the ZED X Mini; Studica:
   see the Jetson README) and measure the mount's X, Y and yaw.
2. **Calibration → Depth camera mounting:** robot on flat floor, press
   **Measure floor**, then **Save**. This sets height, pitch and roll.
3. **Game pieces:** set the model file (e.g. `models/best.engine`). Check the
   distances in the detections table.
4. **Obstacles:** in the map view, the empty floor must show no red. If it
   does, raise *Ignore below*. Set the robot size to match.

### Always: back up settings

**Backup & System → Download settings.json**, and commit
the file (e.g. as `Jetson_Component/config/settings.backup.json`). It holds
the calibrations, and is lost if the Jetson is reinstalled.

---

## 6. How the robot uses vision

All of this is already wired in `RobotContainer`:

| Class | Does |
|---|---|
| [`SystemcoreVision`](src/main/java/frc/robot/subsystems/SystemcoreVision.java) | Corrects the swerve pose estimate with the AprilTag cameras in the Systemcore's USB ports. Holds the table of ports and camera positions. The simulator runs the same class |
| [`JetsonDepthVision`](src/main/java/frc/robot/subsystems/JetsonDepthVision.java) | Puts the depth camera's game pieces and obstacles on the field using the robot's pose at capture time. Remembers obstacles for 1 s (ignoring the field walls) and tracks how fast they move. Estimates each one's **collision probability**. In **autonomous** it steers PathPlanner path following around obstacles (slows or stops when there is no way around) and gives them to PathPlanner's pathfinder |
| [`autonomy/CollisionPredictor`](src/main/java/frc/robot/autonomy/CollisionPredictor.java) | Time to collision and collision probability per obstacle. Picks the safest velocity close to the one asked for: turns up to 90° to either side, slows, backs off, or dodges something driving at a stopped robot |
| [`autonomy/GamePieceMap`](src/main/java/frc/robot/autonomy/GamePieceMap.java) | Remembers pieces the camera has seen (8 s), drops ones that are gone, and scores each by how many pieces are around it. The target is the most crowded area that isn't too far away |
| [`autonomy/GridPlanner`](src/main/java/frc/robot/autonomy/GridPlanner.java) | Shortest route around the known obstacles (A* on a 15 cm grid, under 1 ms) |
| [`autonomy/CollectGamePiecesCommand`](src/main/java/frc/robot/autonomy/CollectGamePiecesCommand.java) | Drives to the best piece along the planned route, with avoidance, facing it. Looks around when nothing is known and explores search points. Run your intake alongside it |
| Auto **Collect Game Pieces (vision)** | The command above as a full auto (dashboard chooser and the simulator) |
| Named commands `DriveToGamePiece`, `DriveToGamePieceCluster`, `CollectGamePieces` | Pathfind to the nearest seen piece / to the best piece in the densest cluster / run the collect command (give it a timeout). Use them as steps in PathPlanner autos |

What the autonomy decides is published under `/Autonomy` (obstacles with risk,
remembered pieces, target, route, avoidance), and the simulator draws all of it
(see [sim-ui/USER_GUIDE.md](sim-ui/USER_GUIDE.md), *Collect game pieces with the depth camera*).

Things to know before trusting it on the field:

- There is only one depth camera, at the front, and it only sees ahead (90°). A robot
  that comes from the side or from behind is not seen until the robot turns toward it.
  The four corner AprilTag cameras don't help here: they only report tags.
- In a FUEL pile, YOLO reports at most **Max detections** pieces per frame (now 50 by
  default), and the front row hides the balls behind it. The robot code doesn't
  forget a piece just because a nearer ball or another robot is in the way.
- Robot size, intake reach, speeds and search points are in `CollectGamePiecesCommand.Config`,
  and the safety margins are in `CollisionPredictor.Config`. Set them for the real robot.
- The BUMPs are ramps that robots drive over. If the depth camera reports them as
  obstacles, raise **Obstacles → min height** in Vision-ui above their height.
- Unit tests: `./gradlew test` (`src/test/java/frc/robot/autonomy`).

Tuning constants (vision trust, obstacle memory and tracking) are at the top of
each class. To check the data live, open **AdvantageScope** or **OutlineViewer**
and look at `/Telemetry/SystemcoreVision` and `/JetsonVision`.

### Temporary: Limelight library

Limelight's vendordep file can't be installed on WPILib 2027 beta yet, so `build.gradle` lists the
library directly. Once a beta vendordep is out, follow the removal steps there under
**TEMPORARY: LIMELIGHT LIBRARY**. The build reminds you if you forget.

### Temporary: PathPlanner workaround

PathPlanner has no release for WPILib 2027 beta yet. We use its alpha plus a small stand-in class
(`pathplanner-shim/`). When the beta vendordep comes out, follow the removal steps in
`build.gradle` under **TEMPORARY: PATHPLANNER WORKAROUND**. The build reminds you if you install
the vendordep while the workaround is still there.

---

## 7. Troubleshooting

| Problem | Check |
|---|---|
| Vision-ui says *API: offline* | Laptop on the robot network? Ping `10.95.20.12`. Service running? `systemctl status jetson-vision` |
| *Robot NT: not connected* | Robot on? Team number on the NetworkTables tab = 9520? |
| Warning *camera ... is not sending pictures* | Is it in the port that the `CAMERAS` table says? Live picture on the Systemcore's **Cameras** page? |
| Cameras see tags but the pose is not corrected | `kMountsMeasured` still false? |
| Robot pose jumps or is wrong | Calibrate the camera; recheck its port and position in `CAMERAS` (pitch sign!); AndyMark or Welded field |
| Jetson: *model not found* / *ultralytics not installed* | See [models/README.md](Jetson_Component/models/README.md) and the PyTorch step in the Jetson README |
| Jetson: floor shows as obstacles | Run the floor calibration again; raise *Ignore below* |
| Logs | `journalctl -u jetson-vision -f` |
