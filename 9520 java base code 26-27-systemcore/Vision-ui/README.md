# Vision-ui: settings front end for the vision coprocessors

A static web app that runs on your laptop. It edits every setting of the
headless vision services through their HTTP APIs:

- the Mini PC ([`../MiniPc_Component`](../MiniPc_Component)), AprilTags;
- the Jetson ([`../Jetson_Component`](../Jetson_Component)), depth camera game
  pieces, obstacles and AprilTags. When connected to a Jetson, the extra tabs
  **Depth camera**, **Game pieces** and **Obstacles** appear, plus depth
  mounting calibration on the Calibration tab.

Switch between devices with the **devices…** list next to Connect (defaults:
Mini PC `10.95.20.11:5800`, Jetson `10.95.20.12:5800`). Devices you connect to are remembered.

## Run

```bash
cd Vision-ui
python3 serve.py                        # opens http://localhost:5801
python3 serve.py --host 10.95.20.11:5800  # prefill the mini PC address
```

No installs needed beyond Python 3. You can also open `index.html` directly
in a browser.

Type an address in the top bar or pick a saved device, then press Connect.
Tabs can be linked directly, e.g. `http://localhost:5801/?host=10.95.20.12:5800#obstacles`.

## Tabs

- **Dashboard**: live annotated stream per camera, FPS and latency, seen tags,
  robot pose, and a field map with each camera's pose.
- **Cameras**: add, duplicate and delete cameras. Device, resolution, FPS,
  rotation, exposure, gain, mounting position, lens intrinsics and debug
  stream quality, next to a live preview.
- **Calibration**: chessboard calibration (start → snapshots → compute → save).
- **Detector**: tag family, decimation, threads, blur, and false-positive filters.
- **Pose & Field**: multi-tag, ambiguity and distance limits, field layout, tag size.
- **NetworkTables**: team number or address, root table, and the topic list.
- **Backup & System**: download or upload `settings.json`, edit the raw JSON,
  restart the service.

Edits are held until you press **Save & Apply**. Turn on **Apply changes
instantly** (top right) to apply as you go, which helps when tuning exposure
against the live view.
