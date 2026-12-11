# MiniPc_Component: headless AprilTag vision

A small PhotonVision-style co-processor service. It runs on the mini PC with no
screen and no web pages. It does three things:

1. Reads one or more USB cameras.
2. Detects AprilTags (WPILib's detector) and solves the robot's field pose
   (multi-tag when two or more tags are visible, single-tag otherwise).
3. Publishes the results to the robot (SystemCore / roboRIO) over NetworkTables 4.

A new install lists the robot's four corner cameras (`front-left`, `front-right`,
`back-left`, `back-right`, 100° lenses facing out along the diagonals, devices
0–3 and placeholder mounts); an existing `config/settings.json` keeps its own list.
Four cameras at 1280×800 is a lot of CPU: if the FPS drops, lower the resolution
or raise *Quad decimate*.

You change settings with the separate front end in [`../Vision-ui`](../Vision-ui),
which talks to this service's JSON API on port **5800**.

## Install on the mini PC (Ubuntu / Debian)

```bash
# copy this folder to the mini PC, then:
cd MiniPc_Component
sudo ./scripts/install.sh
```

This creates `.venv`, installs `requirements.txt`, adds you to the `video`
group, and installs a systemd service that starts at boot and restarts if it
crashes.

```bash
journalctl -u minipc-vision -f          # logs
sudo systemctl restart minipc-vision    # restart
```

To try it without installing: `python3 -m venv .venv && .venv/bin/pip install -r requirements.txt && ./run.sh`

Give the mini PC a **static IP** on the robot network, e.g. `10.95.20.11`
(PhotonVision's usual address). The robot is found by team number (9520 →
`10.95.20.2`); change that on the NetworkTables tab if needed.

## First-time setup (in Vision-ui)

1. **Cameras**: pick each device (prefer `/dev/v4l/by-id/...`), resolution, FPS.
   Turn auto exposure off and lower exposure until tags are sharp while moving.
2. **Calibration**: calibrate every camera at the resolution you will run.
   Until then the camera shows "uncalibrated" and poses are rough.
3. **Mounting**: measure robot center → camera lens (X forward, Y left, Z up),
   and the camera's angles. Pitch is positive when the camera points down.
4. **Pose & Field**: check the field layout (`k2026RebuiltWelded` by default).
5. **Backup**: download `settings.json` and commit it, so a reinstall doesn't lose calibrations.

## What the robot gets

Root table `/MiniPCVision` (changeable). Per camera:

| Topic | Type | Meaning |
|---|---|---|
| `<cam>/botpose` | double[] | `[x, y, z, roll, pitch, yaw, tagCount, avgTagDistance, ambiguity, latencyMs, multiTag, reprojErrorPx]` (meters, radians). Empty = no accepted pose |
| `<cam>/robotPose` | Pose3d struct | Same pose, for AdvantageScope |
| `<cam>/hasTarget`, `<cam>/tagIds` | boolean, int[] | Tags seen this frame |
| `<cam>/targets` | double[] | 10 values per tag: `id, yawDeg, pitchDeg, areaPct, ambiguity, decisionMargin, camToTagX, camToTagY, camToTagZ, distance` |
| `<cam>/latencyMs`, `fps`, `heartbeat`, `connected`, `calibrated` | | Health |
| `status/heartbeat`, `status/cameras` | int, string[] | Service alive / camera list |

`targets` yaw/pitch follow WPILib signs: a tag left of center has positive yaw,
above center has positive pitch.

The robot code side is already written:
[`src/main/java/frc/robot/subsystems/MiniPcVision.java`](../src/main/java/frc/robot/subsystems/MiniPcVision.java)
finds the cameras by name and feeds every `botpose` into
`drivetrain.addVisionMeasurement(...)` with distance-based trust. Tune the
standard deviation constants at the top of that file.

## API (used by Vision-ui)

| Method | Path | |
|---|---|---|
| GET | `/api/status` | Per-camera FPS, latency, tags, pose; NT connection |
| GET / PUT | `/api/config` | Whole settings object (PUT validates, saves, applies live) |
| GET | `/api/devices` | Cameras the OS can see |
| GET | `/api/field` | Layout names, field size, tag poses |
| GET | `/api/cameras/<name>/stream.mjpg` | Annotated debug stream (only encoded while someone watches) |
| GET | `/api/cameras/<name>/snapshot.jpg` | One raw frame |
| POST | `/api/cameras/<name>/calibration/{start,snapshot,compute,save,cancel}` | Chessboard calibration |
| POST | `/api/system/restart` | Exit; systemd restarts the service |

The API has no login. Anyone on the robot network can change settings.

## Notes

- Settings are saved to `config/settings.json` (created on first run, not in git).
- Exposure, gain and brightness change on the running camera. Device,
  resolution, FPS and pixel format reopen the camera, which takes about a second.
- Exposure units are whatever the camera's V4L2 driver uses (often 100 µs steps).
  Check the range with `v4l2-ctl -d /dev/video0 --list-ctrls`.
- Corner order and pose math were checked against WPILib's own
  `AprilTagPoseEstimator` and against rendered tags at known poses.
