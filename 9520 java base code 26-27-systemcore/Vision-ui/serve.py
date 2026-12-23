#!/usr/bin/env python3
"""Serve the MiniPC Vision UI on this laptop (no installs needed).

    python3 serve.py            -> http://localhost:5801
    python3 serve.py --port 8080 --host 10.95.20.11:5800

The page talks straight to the mini PC's API, so this server only hands out
the three static files.
"""

import argparse
import functools
import http.server
import os
import webbrowser

ap = argparse.ArgumentParser()
ap.add_argument("--port", type=int, default=5801)
ap.add_argument("--host", help="mini PC address to prefill, e.g. 10.95.20.11:5800")
ap.add_argument("--no-browser", action="store_true")
args = ap.parse_args()

here = os.path.dirname(os.path.abspath(__file__))
handler = functools.partial(http.server.SimpleHTTPRequestHandler, directory=here)
url = f"http://localhost:{args.port}/" + (f"?host={args.host}" if args.host else "")
with http.server.ThreadingHTTPServer(("127.0.0.1", args.port), handler) as httpd:
    print(f"MiniPC Vision UI at {url}  (Ctrl+C to stop)")
    if not args.no_browser:
        webbrowser.open(url)
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
