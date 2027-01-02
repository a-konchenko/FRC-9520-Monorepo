# FRC 9520 — 2026-2027 Season Code (Systemcore)

Swerve robot code (Java, WPILib 2027, CTRE Phoenix 6, PathPlanner) plus our
vision system: two coprocessors that find AprilTags, game pieces and obstacles
and send the results to the robot over NetworkTables.

This page walks you through setting up everything from scratch. Each part has
its own README with more detail.

| Folder | What it is | Runs on |
|---|---|---|
| `src/` | Robot code | Robot controller (Systemcore) |
| [`MiniPc_Component/`](MiniPc_Component/README.md) | AprilTag vision service (headless) | Mini PC (Ubuntu) |
| [`Jetson_Component/`](Jetson_Component/README.md) | Depth camera: game pieces (YOLO) + obstacle avoidance, plus AprilTags | Jetson Orin Nano |
| [`Vision-ui/`](Vision-ui/README.md) | Web app to set up, tune and calibrate both coprocessors | Your laptop |
| `sim-ui/` | Browser simulator for the robot code | Your laptop |

---

## 1. Robot network

Every device on the robot uses a fixed address on the radio's network
(team 9520 → `10.95.20.x`):

| Device | Address | Ports |
|---|---|---|
| Radio | `10.95.20.1` | |
| Robot controller | `10.95.20.2` | NetworkTables `5810` |
| Mini PC | `10.95.20.11` (static) | vision API `5800` |
| Jetson | `10.95.20.12` (static) | vision API `5800` |
| Driver laptop | DHCP from the radio | Vision-ui `5801` (local) |

The coprocessors find the robot by team number, so they connect as soon as the
robot is on. Nothing in the robot code needs their IPs.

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
   .venv-vision/bin/pip install -r MiniPc_Component/requirements.txt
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

## 3. Mini PC setup (AprilTag cameras)

Do this once per mini PC. Details: [MiniPc_Component/README.md](MiniPc_Component/README.md).

1. **Install Ubuntu** 22.04 or 24.04 (Desktop or Server) and create a user.
2. **Set a static IP** on the robot-facing Ethernet port.
   - Ubuntu Desktop: find the connection name with `nmcli con show`, then:
     ```bash
     sudo nmcli con mod "Wired connection 1" ipv4.method manual \
          ipv4.addresses 10.95.20.11/24 ipv4.gateway 10.95.20.1
     sudo nmcli con up "Wired connection 1"
     ```
   - Ubuntu Server: put the same address in `/etc/netplan/`.
3. **Get the code.** Clone the repo, or copy `MiniPc_Component/` onto the mini PC:
   ```bash
   git clone -b 9520-systemcore-java https://github.com/a-konchenko/FRC-9520-Monorepo
   cd "FRC-9520-Monorepo/9520 java base code 26-27-systemcore/MiniPc_Component"
   ```
4. **Install the service** (it starts at boot from now on):
   ```bash
   sudo ./scripts/install.sh
   ```
5. **Plug in the USB cameras.** The robot has four 100° cameras, one on each
   corner facing out. A new install already lists them as `front-left`,
   `front-right`, `back-left` and `back-right` (devices 0–3, placeholder mounts).
   Set the real device paths and mounts in Vision-ui. Reboot once so the `video`
   group change applies.
6. **Check it:** `journalctl -u minipc-vision -f` should show `opened /dev/...`
   for each camera. From a laptop on the robot network, open
   <http://10.95.20.11:5800/api/status>.

---

## 4. Jetson setup (depth camera: game pieces + obstacles)

Do this once per Jetson. Full steps, camera drivers and the YOLO model guide:
[Jetson_Component/README.md](Jetson_Component/README.md). In short:

1. Flash **JetPack 6.x** onto the Orin Nano and finish first boot.
2. Set the static IP `10.95.20.12` (same `nmcli` commands as above).
3. Install your depth camera's driver/SDK (ZED X Mini or Studica, see the Jetson README).
4. Clone the **whole repo**, because the Jetson reuses `MiniPc_Component/`:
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

## 5. Setting up vision with Vision-ui

Run this on your laptop while it's on the robot network:

```bash
cd Vision-ui
python3 serve.py          # opens http://localhost:5801
```

Use the **devices…** list next to *Connect* to switch between the Mini PC and
the Jetson. A coprocessor keeps its settings after you close the page.

### First-time checklist: Mini PC (each AprilTag camera)

1. **Cameras:** pick the device (prefer `/dev/v4l/by-id/...`), resolution and FPS.
   Turn **auto exposure off** and lower exposure until tags stay sharp while the robot moves.
2. **Calibration:** print a chessboard and tape it flat. Enter its inner-corner
   count and square size. Take 15–30 snapshots from many angles, then Compute
   and Save. Aim for RMS under 0.5 px. Calibrate at the resolution you will run.
3. **Cameras → Mounting:** measure from the robot's center (on the floor) to
   the lens. X is forward, Y is left, Z is up, in meters. Pitch is **positive
   when tilted down**.
4. **Pose & Field:** check the field layout (`k2026RebuiltWelded` by default).
5. **Dashboard:** the robot's pose on the field map should match where the robot really is.

### First-time checklist: Jetson

1. **Depth camera:** set the camera type (`zed` for the ZED X Mini; Studica:
   see the Jetson README) and measure the mount's X, Y and yaw.
2. **Calibration → Depth camera mounting:** robot on flat floor, press
   **Measure floor**, then **Save**. This sets height, pitch and roll.
3. **Game pieces:** set the model file (e.g. `models/best.engine`). Check the
   distances in the detections table.
4. **Obstacles:** in the map view, the empty floor must show no red. If it
   does, raise *Ignore below*. Set the robot size to match.

### Always: back up settings

**Backup & System → Download settings.json** for each coprocessor, and commit
the files (e.g. as `MiniPc_Component/config/settings.backup.json`). They hold
the calibrations, and are lost if a coprocessor is reinstalled.

---

## 6. How the robot uses vision

All of this is already wired in `RobotContainer`:

| Class | Does |
|---|---|
| [`MiniPcVision`](src/main/java/frc/robot/subsystems/MiniPcVision.java) | Fuses AprilTag poses from the Mini PC (`/MiniPCVision`), and a second instance from the Jetson (`/JetsonVision`), into the swerve pose estimator |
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
and look at `/MiniPCVision` and `/JetsonVision` (`robotPose` shows as a 3D pose).

### Temporary: PathPlanner workaround

PathPlanner has no release for WPILib 2027 beta yet. We use its alpha plus a small stand-in class
(`pathplanner-shim/`). When the beta vendordep comes out, follow the removal steps in
`build.gradle` under **TEMPORARY: PATHPLANNER WORKAROUND**. The build reminds you if you install
the vendordep while the workaround is still there.

---

## 7. Troubleshooting

| Problem | Check |
|---|---|
| Vision-ui says *API: offline* | Laptop on the robot network? Ping `10.95.20.11` / `.12`. Service running? `systemctl status minipc-vision` (or `jetson-vision`) |
| *Robot NT: not connected* | Robot on? Team number on the NetworkTables tab = 9520? |
| Camera shows *no camera* | `ls /dev/v4l/by-id/`; replug; user in `video` group (reboot after install) |
| Robot pose jumps or is wrong | Calibrate the camera; recheck the mount (pitch sign!); field layout; raise *Min decision margin* |
| Jetson: *model not found* / *ultralytics not installed* | See [models/README.md](Jetson_Component/models/README.md) and the PyTorch step in the Jetson README |
| Jetson: floor shows as obstacles | Run the floor calibration again; raise *Ignore below* |
| Logs | `journalctl -u minipc-vision -f`, `journalctl -u jetson-vision -f` |
