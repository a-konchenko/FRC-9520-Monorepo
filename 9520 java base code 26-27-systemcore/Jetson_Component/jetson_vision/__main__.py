"""Run with:  python -m jetson_vision [--config config/settings.json]"""

from __future__ import annotations

import argparse
import logging
import os
import signal
import threading

from vision_common.api import serve

from . import config
from .api import make_jetson_handler
from .service import JetsonService

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def main() -> None:
    ap = argparse.ArgumentParser(description="Jetson depth + AprilTag vision -> NetworkTables")
    ap.add_argument("--config", default=os.path.join(HERE, "config", "settings.json"))
    ap.add_argument("--port", type=int)
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args()
    logging.basicConfig(level=logging.DEBUG if args.verbose else logging.INFO,
                        format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    store = config.store(args.config)
    cfg = store.get()
    service = JetsonService(store)
    service.start()
    httpd = serve(service, cfg["server"]["host"], args.port or int(cfg["server"]["port"]),
                  make_jetson_handler(service))
    stop = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    stop.wait()
    logging.info("shutting down")
    httpd.shutdown()
    service.stop()


if __name__ == "__main__":
    main()
