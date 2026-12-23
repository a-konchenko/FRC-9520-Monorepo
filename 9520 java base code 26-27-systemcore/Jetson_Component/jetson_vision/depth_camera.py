"""Depth camera backends. Each returns color + depth aligned to the color image.

Backends import their SDK only when used, so the service runs with whichever
SDK is installed. Those SDKs exist only on the Jetson, so their imports are
marked for the editor's type checker; that is expected, not a bug:
  zed        ZED X Mini (or any ZED). ZED SDK + pyzed (installed by the ZED SDK installer).
  orbbec     Orbbec cameras via pyorbbecsdk (OrbbecSDK v2).
  realsense  Intel RealSense via pyrealsense2.
  mock       Simulated floor + obstacle + game piece. For testing without hardware.
"""

from __future__ import annotations

import logging
import math
import time
from dataclasses import dataclass

import cv2
import numpy as np

log = logging.getLogger(__name__)


@dataclass
class DepthFrame:
    color: np.ndarray  # HxWx3 BGR uint8
    depth: np.ndarray  # HxW float32 meters, aligned to color; 0 or nan = no data
    K: np.ndarray  # 3x3 color camera matrix
    dist: np.ndarray  # color distortion coefficients
    grabbed: float  # time.monotonic() when the frame arrived


class DepthCamera:
    """Common interface. open() raises with a readable message when it can't."""

    name = "base"

    def __init__(self, cfg: dict):
        self.cfg = cfg
        self.K = np.eye(3)
        self.dist = np.zeros(5)
        self.info: dict = {}

    def open(self) -> None:
        raise NotImplementedError

    def grab(self) -> DepthFrame | None:
        raise NotImplementedError

    def close(self) -> None:
        pass

    def factory_intrinsics(self) -> dict:
        return {"fx": float(self.K[0, 0]), "fy": float(self.K[1, 1]), "cx": float(self.K[0, 2]),
                "cy": float(self.K[1, 2]), "dist": [float(x) for x in self.dist.reshape(-1)]}

    def _frame(self, color, depth, grabbed) -> DepthFrame:
        K, dist = self.K, self.dist
        if self.cfg["overrideIntrinsics"] and float(self.cfg["intrinsics"]["fx"]) > 0:
            i = self.cfg["intrinsics"]
            K = np.array([[i["fx"], 0, i["cx"]], [0, i["fy"], i["cy"]], [0, 0, 1]], dtype=np.float64)
            dist = np.array(i["dist"] or [0, 0, 0, 0, 0], dtype=np.float64)
        return DepthFrame(color, depth, K, dist, grabbed)


# --------------------------------------------------------------------------- ZED
class ZedCamera(DepthCamera):
    name = "zed"

    def open(self) -> None:
        try:
            # ZED SDK, Jetson only: not installed on dev laptops.
            import pyzed.sl as sl  # pyright: ignore[reportMissingImports]
        except ImportError as e:
            raise RuntimeError("pyzed not installed: install the ZED SDK, then run its get_python_api.py") from e
        self.sl = sl
        c = self.cfg
        init = sl.InitParameters()
        init.camera_resolution = getattr(sl.RESOLUTION, c["zedResolution"], sl.RESOLUTION.SVGA)
        init.camera_fps = int(c["fps"])
        mode = getattr(sl.DEPTH_MODE, c["zedDepthMode"], None)
        if mode is None:
            log.warning("ZED SDK has no depth mode %s; using PERFORMANCE", c["zedDepthMode"])
            mode = sl.DEPTH_MODE.PERFORMANCE
        init.depth_mode = mode
        init.coordinate_units = sl.UNIT.METER
        init.depth_minimum_distance = float(c["minDepth"])
        init.depth_maximum_distance = float(c["maxDepth"])
        if str(c["serial"]).strip():
            init.set_from_serial_number(int(c["serial"]))
        self.cam = sl.Camera()
        err = self.cam.open(init)
        if err != sl.ERROR_CODE.SUCCESS:
            raise RuntimeError(f"ZED open failed: {err}")
        self.runtime = sl.RuntimeParameters()
        self.img, self.dep = sl.Mat(), sl.Mat()
        info = self.cam.get_camera_information()
        left = info.camera_configuration.calibration_parameters.left_cam
        self.K = np.array([[left.fx, 0, left.cx], [0, left.fy, left.cy], [0, 0, 1]], dtype=np.float64)
        self.dist = np.zeros(5)  # ZED images are already rectified
        res = info.camera_configuration.resolution
        self.info = {"model": str(info.camera_model), "serial": info.serial_number,
                     "width": res.width, "height": res.height, "fps": info.camera_configuration.fps}

    def grab(self) -> DepthFrame | None:
        sl = self.sl
        if self.cam.grab(self.runtime) != sl.ERROR_CODE.SUCCESS:
            return None
        t = time.monotonic()
        self.cam.retrieve_image(self.img, sl.VIEW.LEFT)
        self.cam.retrieve_measure(self.dep, sl.MEASURE.DEPTH)
        color = self.img.get_data()[:, :, :3].copy()  # BGRA -> BGR
        depth = self.dep.get_data().copy()
        depth[~np.isfinite(depth)] = 0
        return self._frame(color, depth, t)

    def close(self) -> None:
        if getattr(self, "cam", None):
            self.cam.close()


# ------------------------------------------------------------------------ Orbbec
class OrbbecCamera(DepthCamera):
    name = "orbbec"

    def open(self) -> None:
        try:
            # Only for Orbbec cameras: not installed on dev laptops.
            import pyorbbecsdk as ob  # pyright: ignore[reportMissingImports]
        except ImportError as e:
            raise RuntimeError("pyorbbecsdk not installed: pip install pyorbbecsdk2") from e
        self.ob = ob
        c = self.cfg
        device = None
        if str(c["serial"]).strip():
            device = ob.Context().query_devices().get_device_by_serial_number(str(c["serial"]))
        self.pipe = ob.Pipeline(device) if device else ob.Pipeline()
        config = ob.Config()
        w, h, fps = int(c["width"]), int(c["height"]), int(c["fps"])

        def profile(sensor, fmt):
            plist = self.pipe.get_stream_profile_list(sensor)
            try:
                return plist.get_video_stream_profile(w, h, fmt, fps)
            except Exception:
                log.warning("Orbbec: %sx%s@%s not offered for %s; using the default", w, h, fps, sensor)
                return plist.get_default_video_stream_profile()

        config.enable_stream(profile(ob.OBSensorType.DEPTH_SENSOR, ob.OBFormat.Y16))
        config.enable_stream(profile(ob.OBSensorType.COLOR_SENSOR, ob.OBFormat.RGB))
        self.pipe.start(config)
        self.align = ob.AlignFilter(align_to_stream=ob.OBStreamType.COLOR_STREAM)
        try:
            p = self.pipe.get_camera_param()
            ri, rd = p.rgb_intrinsic, p.rgb_distortion
            self.K = np.array([[ri.fx, 0, ri.cx], [0, ri.fy, ri.cy], [0, 0, 1]], dtype=np.float64)
            self.dist = np.array([rd.k1, rd.k2, rd.p1, rd.p2, rd.k3], dtype=np.float64)
        except Exception as e:
            log.warning("Orbbec: could not read factory intrinsics (%s); set them in the UI", e)
        try:
            di = self.pipe.get_device().get_device_info()
            self.info = {"model": di.get_name(), "serial": di.get_serial_number()}
        except Exception:
            self.info = {"model": "Orbbec"}

    def grab(self) -> DepthFrame | None:
        frames = self.pipe.wait_for_frames(1000)
        if frames is None:
            return None
        t = time.monotonic()
        frames = self.align.process(frames)
        if frames is None:
            return None
        frames = frames.as_frame_set()
        df, cf = frames.get_depth_frame(), frames.get_color_frame()
        if df is None or cf is None:
            return None
        h, w = df.get_height(), df.get_width()
        depth = np.frombuffer(df.get_data(), dtype=np.uint16).reshape(h, w).astype(np.float32)
        depth *= df.get_depth_scale() / 1000.0  # scale is millimeters per unit
        data = np.asanyarray(cf.get_data())
        fmt = cf.get_format()
        if fmt == self.ob.OBFormat.MJPG:
            color = cv2.imdecode(data, cv2.IMREAD_COLOR)
        else:
            color = cv2.cvtColor(data.reshape(cf.get_height(), cf.get_width(), 3), cv2.COLOR_RGB2BGR)
        return self._frame(color, depth, t)

    def close(self) -> None:
        if getattr(self, "pipe", None):
            self.pipe.stop()


# --------------------------------------------------------------------- RealSense
class RealSenseCamera(DepthCamera):
    name = "realsense"

    def open(self) -> None:
        try:
            # Only for RealSense: not installed on dev laptops.
            import pyrealsense2 as rs  # pyright: ignore[reportMissingImports]
        except ImportError as e:
            raise RuntimeError("pyrealsense2 not installed (build librealsense with Python bindings)") from e
        c = self.cfg
        self.pipe = rs.pipeline()
        config = rs.config()
        if str(c["serial"]).strip():
            config.enable_device(str(c["serial"]))
        w, h, fps = int(c["width"]), int(c["height"]), int(c["fps"])
        config.enable_stream(rs.stream.depth, w, h, rs.format.z16, fps)
        config.enable_stream(rs.stream.color, w, h, rs.format.bgr8, fps)
        prof = self.pipe.start(config)
        self.scale = prof.get_device().first_depth_sensor().get_depth_scale()
        self.align = rs.align(rs.stream.color)
        intr = prof.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        self.K = np.array([[intr.fx, 0, intr.ppx], [0, intr.fy, intr.ppy], [0, 0, 1]], dtype=np.float64)
        self.dist = np.array(intr.coeffs[:5], dtype=np.float64)
        dev = prof.get_device()
        self.info = {"model": dev.get_info(rs.camera_info.name), "serial": dev.get_info(rs.camera_info.serial_number)}

    def grab(self) -> DepthFrame | None:
        frames = self.pipe.wait_for_frames(1000)
        t = time.monotonic()
        frames = self.align.process(frames)
        d, c = frames.get_depth_frame(), frames.get_color_frame()
        if not d or not c:
            return None
        depth = np.asanyarray(d.get_data()).astype(np.float32) * self.scale
        return self._frame(np.asanyarray(c.get_data()).copy(), depth, t)

    def close(self) -> None:
        if getattr(self, "pipe", None):
            self.pipe.stop()


# -------------------------------------------------------------------------- mock
class MockCamera(DepthCamera):
    """Ray-cast scene: flat floor, a robot-sized box (obstacle) and an orange
    game piece, seen from the configured robotToCamera mount. Lets you test the
    whole pipeline, the UI and floor calibration on any computer."""

    name = "mock"
    # (center x, center y, size x, size y, height, BGR color) in robot coordinates
    BOXES = [(2.2, 0.5, 0.8, 0.8, 0.9, (90, 90, 90)), (1.3, -0.4, 0.25, 0.25, 0.15, (0, 140, 255))]

    def open(self) -> None:
        from .geometry3d import rotation_matrix

        w, h = int(self.cfg["width"]), int(self.cfg["height"])
        f = (w / 2) / math.tan(math.radians(43))  # ~86 degree horizontal FOV
        self.K = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1]], dtype=np.float64)
        self.dist = np.zeros(5)
        m = self.cfg["robotToCamera"]
        R = rotation_matrix(m["roll"], m["pitch"], m["yaw"])
        origin = np.array([m["x"], m["y"], m["z"]], dtype=np.float64)
        u, v = np.meshgrid(np.arange(w) + 0.5, np.arange(h) + 0.5)
        # optical ray -> WPILib camera frame (X fwd, Y left, Z up) -> robot frame
        cam = np.stack([np.ones_like(u), -(u - w / 2) / f, -(v - h / 2) / f], axis=-1)
        rays = cam @ R.T
        t = np.full((h, w), np.inf)
        color = np.zeros((h, w, 3), np.uint8)
        color[:] = (60, 50, 40)
        with np.errstate(divide="ignore", invalid="ignore"):
            tf = -origin[2] / rays[..., 2]  # floor z = 0
        floor = (tf > 0) & np.isfinite(tf)
        t[floor] = tf[floor]
        px, py = origin[0] + rays[..., 0] * t, origin[1] + rays[..., 1] * t
        checker = ((np.floor(px * 2) + np.floor(py * 2)) % 2 == 0) & floor
        color[floor] = (110, 110, 100)
        color[checker] = (130, 130, 120)
        for cx, cy, sx, sy, hz, col in self.BOXES:
            lo = np.array([cx - sx / 2, cy - sy / 2, 0.0])
            hi = np.array([cx + sx / 2, cy + sy / 2, hz])
            with np.errstate(divide="ignore", invalid="ignore"):
                t1 = (lo - origin) / rays
                t2 = (hi - origin) / rays
            tmin = np.nanmax(np.minimum(t1, t2), axis=-1)
            tmax = np.nanmin(np.maximum(t1, t2), axis=-1)
            hit = (tmax >= tmin) & (tmin > 0) & (tmin < t)
            t[hit] = tmin[hit]
            color[hit] = col
        depth = (t * 1.0).astype(np.float32)  # distance along the ray with X component 1 = optical z
        depth[~np.isfinite(depth) | (depth > float(self.cfg["maxDepth"]))] = 0
        rng = np.random.default_rng(0)
        noise = rng.normal(0, 0.005, depth.shape).astype(np.float32)
        self._color, self._depth = color, np.where(depth > 0, depth + noise, 0).astype(np.float32)
        self.info = {"model": "mock scene", "serial": "0"}
        self._period = 1.0 / max(1, int(self.cfg["fps"]))
        self._next = time.monotonic()

    def grab(self) -> DepthFrame | None:
        now = time.monotonic()
        if now < self._next:
            time.sleep(self._next - now)
        self._next = max(self._next + self._period, time.monotonic())
        return self._frame(self._color.copy(), self._depth.copy(), time.monotonic())


BACKENDS = {"zed": ZedCamera, "orbbec": OrbbecCamera, "realsense": RealSenseCamera, "mock": MockCamera}


def create(cfg: dict) -> DepthCamera:
    return BACKENDS[cfg["backend"]](cfg)
