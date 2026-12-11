"""Run with:  python -m minipc_vision [--config config/settings.json]"""

from __future__ import annotations

import argparse
import logging
import os
import signal
import threading

from .api import serve
from .config import ConfigStore
from .service import VisionService

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def main() -> None:
    ap = argparse.ArgumentParser(description="Headless AprilTag vision -> NetworkTables")
    ap.add_argument("--config", default=os.path.join(HERE, "config", "settings.json"),
                    help="settings file (created with defaults if missing)")
    ap.add_argument("--port", type=int, help="override the API port from the settings")
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args()

    logging.basicConfig(level=logging.DEBUG if args.verbose else logging.INFO,
                        format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    store = ConfigStore(args.config)
    cfg = store.get()
    service = VisionService(store)
    service.start()
    httpd = serve(service, cfg["server"]["host"], args.port or int(cfg["server"]["port"]))

    stop = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    stop.wait()
    logging.info("shutting down")
    httpd.shutdown()
    service.stop()


if __name__ == "__main__":
    main()
