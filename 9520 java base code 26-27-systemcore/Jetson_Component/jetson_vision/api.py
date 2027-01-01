"""Jetson API = the vision_common API plus /api/depth/... routes."""

from __future__ import annotations

from vision_common.api import ApiError, make_handler
from urllib.parse import parse_qs, urlparse


def make_jetson_handler(service):
    Base = make_handler(service)
    store = service.store

    class Handler(Base):
        def _route(self, method, p):
            if p and p[0] == "depth":
                return self._depth(method, p[1:])
            return super()._route(method, p)

        def _depth(self, method, p):
            w = service.depth
            if w is None:
                raise ApiError(503, "depth worker not running")
            if p == ["stream.mjpg"] and method == "GET":
                view = parse_qs(urlparse(self.path).query).get("view", ["color"])[0]
                return self._mjpeg_gen(w.stream(view))
            if method != "POST":
                raise ApiError(404, "not found")
            if p == ["calibration", "floor"]:
                return self._json(w.calibrate_floor())
            if p == ["calibration", "floor", "save"]:
                b = self._body() or w.floor_result
                if not b:
                    raise ApiError(409, "run the floor calibration first")
                cfg = store.get()
                cfg["depth"]["robotToCamera"].update({k: round(float(b[k]), 4) for k in ("z", "pitch", "roll")})
                store.set(cfg)
                return self._json({"ok": True, "robotToCamera": cfg["depth"]["robotToCamera"]})
            if p == ["calibration", "tags"]:
                b = self._body()
                return self._json(w.calibrate_from_tags(float(b["x"]), float(b["y"]), float(b["heading"])))
            if p == ["calibration", "tags", "save"]:
                b = self._body()
                cfg = store.get()
                cfg["depth"]["robotToCamera"] = {k: round(float(b[k]), 4)
                                                 for k in ("x", "y", "z", "roll", "pitch", "yaw")}
                store.set(cfg)
                return self._json({"ok": True, "robotToCamera": cfg["depth"]["robotToCamera"]})
            if p == ["calibration", "intrinsics", "copy"]:
                st = w.status()
                fi, res = st["factoryIntrinsics"], st["resolution"]
                if not fi or not res:
                    raise ApiError(503, "camera not running")
                cfg = store.get()
                cfg["depth"]["intrinsics"] = {**fi, "width": res[0], "height": res[1], "rms": 0.0}
                store.set(cfg)
                return self._json({"ok": True, "intrinsics": cfg["depth"]["intrinsics"]})
            if p == ["capture"]:
                return self._json({"ok": True, "path": w.capture()})
            raise ApiError(404, "not found")

        def _mjpeg_gen(self, gen):
            self.send_response(200)
            self._cors()
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "close")
            self.end_headers()
            self.close_connection = True
            for jpeg in gen:
                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n")
                self.wfile.write(f"Content-Length: {len(jpeg)}\r\n\r\n".encode())
                self.wfile.write(jpeg)
                self.wfile.write(b"\r\n")

    return Handler
