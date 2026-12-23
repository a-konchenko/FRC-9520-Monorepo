"""Small JSON/MJPEG HTTP API used by the separate Vision-ui front end.

The service itself has no web pages; everything here is JSON or a camera
stream, with CORS open so the UI can be served from any laptop.
"""

from __future__ import annotations

import json
import logging
import os
import platform
import socket
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import unquote, urlparse

import cv2

from . import __version__
from .calibration import Calibrator
from .camera import list_devices
from .detector import field_layout_names
from .geometry import pose_to_list
from .service import VisionService

log = logging.getLogger(__name__)


class ApiError(Exception):
    def __init__(self, status: int, message: str):
        super().__init__(message)
        self.status = status


def make_handler(service: VisionService):
    store = service.store

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"
        server_version = f"MiniPCVision/{__version__}"

        def log_message(self, fmt, *args):  # quiet; errors still go through logging
            log.debug("%s - %s", self.address_string(), fmt % args)

        # -- plumbing --
        def _cors(self):
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Methods", "GET, PUT, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type")

        def _json(self, obj, status=200):
            body = json.dumps(obj).encode()
            self.send_response(status)
            self._cors()
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _body(self) -> dict:
            n = int(self.headers.get("Content-Length") or 0)
            if n == 0:
                return {}
            try:
                return json.loads(self.rfile.read(n))
            except json.JSONDecodeError as e:
                raise ApiError(400, f"bad JSON: {e}") from e

        def _worker(self, name):
            w = service.worker(name)
            if w is None:
                raise ApiError(404, f"no camera named '{name}'")
            return w

        def _dispatch(self, method):
            parts = [unquote(p) for p in urlparse(self.path).path.strip("/").split("/") if p]
            try:
                if not parts or parts[0] != "api":
                    raise ApiError(404, "not found (this service has no web pages; run Vision-ui)")
                self._route(method, parts[1:])
            except ApiError as e:
                self._json({"error": str(e)}, e.status)
            except (ValueError, KeyError, TypeError) as e:
                self._json({"error": str(e)}, 400)
            except (BrokenPipeError, ConnectionResetError):
                pass
            except Exception as e:
                log.exception("API error")
                self._json({"error": str(e)}, 500)

        def do_OPTIONS(self):
            self.send_response(HTTPStatus.NO_CONTENT)
            self._cors()
            self.send_header("Content-Length", "0")
            self.end_headers()

        def do_GET(self):
            self._dispatch("GET")

        def do_PUT(self):
            self._dispatch("PUT")

        def do_POST(self):
            self._dispatch("POST")

        # -- routes --
        def _route(self, method, p):
            if p == ["info"] and method == "GET":
                return self._json({"version": __version__, "hostname": socket.gethostname(),
                                   "platform": platform.platform(), "configPath": store.path,
                                   "kind": service.kind, "features": service.features})
            if p == ["status"] and method == "GET":
                return self._json(service.status())
            if p == ["config"]:
                if method == "GET":
                    return self._json(store.get())
                if method == "PUT":
                    return self._json(store.set(self._body()))
            if p == ["devices"] and method == "GET":
                return self._json(list_devices())
            if p == ["field"] and method == "GET":
                layout = service.layout(store.get())
                tags = [{"id": t.ID, "pose": pose_to_list(t.pose)} for t in layout.getTags()]
                return self._json({"layouts": field_layout_names(), "length": layout.getFieldLength(),
                                   "width": layout.getFieldWidth(), "tags": sorted(tags, key=lambda t: t["id"]),
                                   "error": service.field_error})
            if p == ["system", "restart"] and method == "POST":
                self._json({"ok": True, "message": "restarting"})
                threading.Thread(target=_restart_soon, daemon=True).start()
                return None
            if len(p) >= 3 and p[0] == "cameras":
                return self._camera_route(method, p[1], p[2:])
            raise ApiError(404, "not found")

        def _camera_route(self, method, name, p):
            w = self._worker(name)
            if p == ["stream.mjpg"] and method == "GET":
                return self._mjpeg(w)
            if p == ["snapshot.jpg"] and method == "GET":
                gray = w.snapshot_gray()
                if gray is None:
                    raise ApiError(503, "no frame yet")
                ok, buf = cv2.imencode(".jpg", gray, [cv2.IMWRITE_JPEG_QUALITY, 90])
                self.send_response(200)
                self._cors()
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(buf)))
                self.end_headers()
                self.wfile.write(buf.tobytes())
                return None
            if len(p) == 2 and p[0] == "calibration" and method == "POST":
                return self._calibration(w, p[1])
            raise ApiError(404, "not found")

        def _calibration(self, w, action):
            if action == "start":
                b = self._body()
                w.calibrator = Calibrator(int(b.get("cols", 9)), int(b.get("rows", 6)),
                                          float(b.get("square", 0.025)))
                return self._json({"ok": True, "snapshots": 0})
            cal = w.calibrator
            if action == "cancel":
                w.calibrator = None
                return self._json({"ok": True})
            if cal is None:
                raise ApiError(409, "calibration not started")
            if action == "snapshot":
                gray = w.snapshot_gray()
                if gray is None:
                    raise ApiError(503, "no frame yet")
                found = cal.snapshot(gray)
                return self._json({"found": found, "snapshots": cal.count})
            if action == "compute":
                return self._json(cal.compute())
            if action == "save":
                if not cal.result:
                    raise ApiError(409, "compute first")
                intr = {k: v for k, v in cal.result.items() if k != "snapshots"}
                store.update_camera(w.name, {"intrinsics": intr})
                w.calibrator = None
                return self._json({"ok": True, "intrinsics": intr})
            raise ApiError(404, f"unknown calibration action '{action}'")

        def _mjpeg(self, w):
            self.send_response(200)
            self._cors()
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "close")
            self.end_headers()
            self.close_connection = True
            for jpeg in w.stream():
                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n")
                self.wfile.write(f"Content-Length: {len(jpeg)}\r\n\r\n".encode())
                self.wfile.write(jpeg)
                self.wfile.write(b"\r\n")

    return Handler


def _restart_soon():
    time.sleep(0.5)
    log.warning("restart requested from the UI; exiting so systemd restarts the service")
    os._exit(3)


def serve(service: VisionService, host: str, port: int, handler=None) -> ThreadingHTTPServer:
    httpd = ThreadingHTTPServer((host, port), handler or make_handler(service))
    httpd.daemon_threads = True
    threading.Thread(target=httpd.serve_forever, name="http", daemon=True).start()
    log.info("API listening on http://%s:%d/api", host, port)
    return httpd
