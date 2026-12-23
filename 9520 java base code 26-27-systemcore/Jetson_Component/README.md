# Jetson_Component: depth camera vision on a Jetson Orin Nano

A headless service for the Jetson that does four things:

- **Game pieces** with a YOLO model on the depth camera's color image. Depth gives
  each piece's 3D position relative to the robot.
- **Obstacles** from the depth image: other robots and field elements as boxes
  around the robot, plus nearest-obstacle distance per direction. Used for
  avoidance during auto.
- **AprilTags** on the depth camera's color image (optional), and on any extra
  USB cameras you add. This reuses the Mini PC's AprilTag code from
  [`../MiniPc_Component`](../MiniPc_Component), so keep both folders together.
- **NetworkTables** publishing to the robot under `/JetsonVision`.

Settings and calibration are in the same front end as the Mini PC,
[`../Vision-ui`](../Vision-ui). Pick "Jetson" in its device list and the depth tabs appear.

## Supported depth cameras

| Camera | `Camera type` | SDK |
|---|---|---|
| ZED X Mini (and other ZEDs) | `zed` | ZED SDK for JetPack. Its installer offers the Python API (`pyzed`) |
| Orbbec-based cameras | `orbbec` | `pip install pyorbbecsdk2` |
| Intel RealSense | `realsense` | librealsense with Python bindings |
| none (testing) | `mock` | Simulated floor, obstacle and game piece |

## Setting up a Jetson from scratch

Work through these in order. You need the Jetson with a monitor, keyboard and
internet (plug its Ethernet into a home or school network for the installs),
plus your laptop.

### 1. Flash JetPack 6

Install **JetPack 6.x** on the Orin Nano. Either write NVIDIA's SD-card image
for the Orin Nano Developer Kit, or use **NVIDIA SDK Manager** from an Ubuntu
PC for NVMe storage. Follow NVIDIA's "Jetson Orin Nano Developer Kit — Getting
Started" guide. Finish the first-boot setup and create a user.

Then:

```bash
sudo apt update && sudo apt upgrade -y
cat /etc/nv_tegra_release     # your L4T version: you need it for camera drivers
sudo nvpmodel -m 0            # max power mode
sudo jetson_clocks            # max clocks (add to startup if you like)
```

### 2. Depth camera driver / SDK

**ZED X Mini** (`Camera type` = `zed`)

1. The ZED X Mini is a GMSL2 camera. It plugs into a **Stereolabs ZED Link**
   capture card on the Jetson, not into USB.
2. From stereolabs.com, download and install the **ZED Link driver** (`.deb`)
   that matches your L4T version, then reboot.
3. Download the **ZED SDK for JetPack 6** (a `.run` file) and install it:
   ```bash
   chmod +x ZED_SDK_*.run && ./ZED_SDK_*.run
   ```
   Say yes to the Python API. Our install script also runs it again for our
   Python environment.
4. Test: run `/usr/local/zed/tools/ZED_Explorer`. You should see the camera image.

**Studica 3D depth camera**

Studica doesn't say which depth chip or SDK the camera uses. Plug it into the
Jetson's USB 3 port and run `lsusb`:

| Vendor ID in `lsusb` | Maker | `Camera type` | What to install |
|---|---|---|---|
| `2bc5` | Orbbec | `orbbec` | Our install script installs `pyorbbecsdk2`. Also install Orbbec's udev rules (see the pyorbbecsdk README), then replug |
| `8086` | Intel RealSense | `realsense` | Build librealsense with Python bindings (Intel's Jetson install guide) |
| anything else | ? | | Send the ID to the programming lead. A backend can be added in `jetson_vision/depth_camera.py` (about 50 lines) |

**No camera yet?** Use `Camera type` = `mock` and model `mock`. It simulates a
floor, an obstacle and a game piece, so you can try everything.

### 3. Static IP for the robot network

```bash
nmcli con show                                   # find the wired connection name
sudo nmcli con mod "Wired connection 1" ipv4.method manual \
     ipv4.addresses 10.95.20.12/24 ipv4.gateway 10.95.20.1
sudo nmcli con up "Wired connection 1"
```

Do this **after** the installs below if you're still using that port for internet.

### 4. Get the code and install the service

The whole repo is needed, because the Jetson reuses `MiniPc_Component/`:

```bash
git clone -b 9520-systemcore-java https://github.com/a-konchenko/FRC-9520-Monorepo
cd "FRC-9520-Monorepo/9520 java base code 26-27-systemcore/Jetson_Component"
sudo ./scripts/install.sh
```

The script:
- installs system packages;
- creates `.venv`, which can see JetPack's OpenCV, TensorRT and the ZED SDK's `pyzed`;
- installs the WPILib Python packages and `pyorbbecsdk2`;
- installs `ultralytics` if a CUDA build of PyTorch is present;
- installs and starts the `jetson-vision` service, which starts at boot.

### 5. PyTorch + Ultralytics (for YOLO)

YOLO needs **NVIDIA's CUDA build of PyTorch** for your JetPack. The normal
`pip install torch` gives a CPU-only build on the Jetson. If the install script
printed `No CUDA torch found`:

1. Follow the Ultralytics docs guide **"NVIDIA Jetson"**, JetPack 6 section.
   Install its torch and torchvision wheels with `.venv/bin/pip`, not the
   system pip.
2. Check it:
   ```bash
   .venv/bin/python -c "import torch; print(torch.cuda.is_available())"   # must print True
   ```
3. Then install Ultralytics and restart:
   ```bash
   .venv/bin/pip install ultralytics
   sudo systemctl restart jetson-vision
   ```

### 6. Game-piece model

Follow [models/README.md](models/README.md): capture images, label, train a
**nano** model on a PC, copy `best.pt` to `Jetson_Component/models/`, and
export it **on the Jetson**:

```bash
cd Jetson_Component/models
../.venv/bin/yolo export model=best.pt format=engine half=True imgsz=640
```

Then set *Game pieces → Model file* to `models/best.engine` in Vision-ui.

### 7. Check it works

```bash
journalctl -u jetson-vision -f       # live log; look for "depth camera open"
sudo systemctl restart jetson-vision # after changing anything by hand
```

From a laptop on the robot network, open <http://10.95.20.12:5800/api/status>,
or connect with Vision-ui (see [Setup in Vision-ui](#setup-in-vision-ui)).

To run it by hand while debugging, stop the service first:
`sudo systemctl stop jetson-vision && ./run.sh -v`.

## GPU memory (8 GB shared on the Orin Nano)

- Use a **nano** YOLO model (yolo11n / yolov8n), exported **on the Jetson** to a
  TensorRT FP16 `.engine`. It takes roughly 100–300 MB. See [models/README.md](models/README.md).
- ZED depth: `NEURAL_LIGHT` gives good depth with modest GPU use. `PERFORMANCE`
  uses the least GPU and leaves the most for YOLO.
- If it's tight, lower the YOLO input size (416), run YOLO on every 2nd frame,
  or use ZED `SVGA` resolution. Obstacles don't use the GPU.
- **Max detections** defaults to 50: in 2026 there are hundreds of FUEL on the
  floor, and with only 10 the robot saw just a few balls of a pile. Raising it
  costs almost nothing on the GPU.

## Setup in Vision-ui

1. **Depth camera** tab: camera type, resolution, depth range. Measure X/Y/yaw of the mount.
2. **Calibration** tab, *Depth camera mounting*:
   - **Floor**: robot on flat floor, press *Measure floor*. This sets camera
     height, pitch and roll from the floor plane (accurate to about a millimeter
     and a tenth of a degree in testing).
   - **AprilTags**: optional. Robot at a known field spot facing a known
     heading. This computes the full mount, including X, Y and yaw.
   - Lens intrinsics come from the camera's factory calibration. Nothing to do.
3. **Game pieces** tab: set the model file. Use *Capture training image* to
   build a dataset, then follow [models/README.md](models/README.md). Set
   *Center offset* to half the piece's size so positions are piece centers.
4. **Obstacles** tab: set *Ignore below* above floor noise and your robot's
   size. Check the map view: the floor must be empty.
5. **Backup & System**: download `settings.json` and commit it.

## What the robot gets (`/JetsonVision/<depth>/…`, robot-relative, meters)

| Topic | |
|---|---|
| `pieces/data` | double[] 7 per piece: `classId, confidence, x, y, z, distance, angleDeg`, nearest first |
| `pieces/classes` | string[] class names |
| `obstacles/boxes` | double[] 6 per obstacle: `minX, minY, maxX, maxY, height, distance`, nearest first |
| `obstacles/sectors`, `sectorAnglesDeg` | nearest obstacle per slice of the view (right → left) |
| `obstacles/nearest` | nearest obstacle distance (equals range when clear) |
| `status/latencyMs`, `fps`, `heartbeat`, `connected` | health |
| `botpose`, `robotPose`, `targets`, … | AprilTag results from the depth camera (same format as the Mini PC) |

Robot code is in place:
- [`JetsonDepthVision.java`](../src/main/java/frc/robot/subsystems/JetsonDepthVision.java)
  converts pieces and obstacles to field coordinates, using the robot's pose at
  capture time. Obstacles keep the orientation the camera saw them in. It keeps a
  1-second obstacle memory, ignores the field walls and estimates how fast each
  obstacle moves. It also gives each obstacle a collision probability. During
  **autonomous only** it:
  - feeds obstacles (grown by the robot's size) to PathPlanner's pathfinder
    (`Pathfinding.setDynamicObstacles`), so `AutoBuilder.pathfindToPose` routes around them;
  - steers PathPlanner path following around obstacles in the way, and slows,
    stops or backs off when there is no way around (the hook is
    `CommandSwerveDrivetrain.setPathSpeedFilter`).
- The **Collect Game Pieces (vision)** auto and the named commands
  **`DriveToGamePiece`**, **`DriveToGamePieceCluster`** and **`CollectGamePieces`**
  go for game pieces, preferring crowded areas. See the root README, section 6.
- A second `MiniPcVision` instance reads the Jetson's AprilTag poses into the pose estimator.

Tune the constants at the top of `JetsonDepthVision.java` (obstacle memory and
tracking, camera view for the piece memory) and the `Config` classes in
`src/main/java/frc/robot/autonomy/`. Try it all in the simulator first
(`sim-ui/`, *Collect game pieces with the depth camera* in its user guide).

## Notes

- Pre-built paths (.path files) are followed as drawn. Avoidance can only slow
  or stop them. Only *pathfinding* commands route around obstacles.
- The API adds `/api/depth/...` endpoints (`stream.mjpg?view=color|depth|map`,
  `calibration/floor`, `calibration/tags`, `capture`) to the Mini PC API.
- Tested here with the `mock` camera and a mock detector. The full service,
  floor calibration, obstacle boxes, NetworkTables output and the UI were
  checked. The ZED, Orbbec, RealSense and real YOLO paths are written to each
  SDK's documented API but haven't run on hardware yet.
