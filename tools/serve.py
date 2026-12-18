#!/usr/bin/env python3
"""Local preview server: serves docs/ and accepts the viewer's capture uploads into media/.

Usage: python tools/serve.py [port]   (binds 127.0.0.1 only)
"""
import os
import re
import sys
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MEDIA = os.path.join(ROOT, "media")


class Handler(SimpleHTTPRequestHandler):
    def __init__(self, *a, **k):
        super().__init__(*a, directory=os.path.join(ROOT, "docs"), **k)

    def do_POST(self):
        u = urlparse(self.path)
        name = parse_qs(u.query).get("name", [""])[0]
        if u.path != "/upload" or not re.fullmatch(r"[A-Za-z0-9_\-]+\.(gif|png)", name):
            self.send_error(400)
            return
        data = self.rfile.read(int(self.headers.get("Content-Length", "0")))
        os.makedirs(MEDIA, exist_ok=True)
        with open(os.path.join(MEDIA, name), "wb") as f:
            f.write(data)
        self.send_response(200)
        self.end_headers()
        self.wfile.write(b"ok")


if __name__ == "__main__":
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 8765
    ThreadingHTTPServer(("127.0.0.1", port), Handler).serve_forever()
