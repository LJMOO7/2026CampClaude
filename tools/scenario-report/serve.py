#!/usr/bin/env python3
"""Serves the scenario report page, and lets its button set control.json.

  python3 tools/scenario-report/serve.py        # then open http://localhost:8765/
"""
import http.server
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
CONTROL = os.path.join(HERE, "control.json")


class Handler(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *a, **k):
        super().__init__(*a, directory=HERE, **k)

    def end_headers(self):
        self.send_header("Cache-Control", "no-store")
        super().end_headers()

    def do_POST(self):
        if self.path != "/control":
            self.send_error(404)
            return
        body = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))) or b"{}")
        keep = bool(body.get("keepRunning"))
        tmp = CONTROL + ".tmp"
        with open(tmp, "w") as f:
            json.dump({"keepRunning": keep}, f)
        os.replace(tmp, CONTROL)
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.end_headers()
        self.wfile.write(json.dumps({"keepRunning": keep}).encode())

    def log_message(self, *a):
        pass


if __name__ == "__main__":
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 8765
    http.server.ThreadingHTTPServer(("0.0.0.0", port), Handler).serve_forever()
