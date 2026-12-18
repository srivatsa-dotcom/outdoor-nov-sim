"""HTTP API for one ROS distro container (standard library only).

GET  /api/info                 distro, sim status
GET  /api/worlds               built worlds
POST /api/world                {"lat","lon","size"} -> build terrain from real elevation + imagery
GET  /worlds/<id>/<file>       heights.bin, texture.jpg, meta.json for the browser 3D view
GET  /api/robots               built-in + uploaded robots
PUT  /api/robots               body = robot zip, header X-Filename
DELETE /api/robots/<id>
POST /api/sim/start            {"world","robot"}
POST /api/sim/stop
GET  /api/sim/log
"""
import json
import os
import re
import tempfile
import traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import robots
import sim
import terrain

DATA = os.environ.get("DATA", "/data")
MAX_JSON, MAX_ZIP = 1 << 20, 300 << 20
FILES = {"heights.bin": "application/octet-stream", "texture.jpg": "image/jpeg", "meta.json": "application/json", "buildings.json": "application/json",
         "roads.json": "application/json", "concrete.png": "image/png", "asphalt.png": "image/png", "dirt.png": "image/png"}


class Handler(BaseHTTPRequestHandler):
    def _send(self, code, body, ctype="application/json"):
        data = body if isinstance(body, bytes) else json.dumps(body).encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store" if ctype == "application/json" else "max-age=3600")
        self.end_headers()
        self.wfile.write(data)

    def _json(self):
        n = int(self.headers.get("Content-Length") or 0)
        if n > MAX_JSON:
            raise ValueError("Request too large")
        return json.loads(self.rfile.read(n) or b"{}")

    def _route(self, method):
        p = self.path.split("?", 1)[0]
        if method == "GET" and p == "/api/info":
            return self._send(200, {"distro": sim.DISTRO, "sim": sim.status()})
        if method == "GET" and p == "/api/worlds":
            root = f"{DATA}/worlds"
            out = [json.load(open(f"{root}/{w}/meta.json")) for w in sorted(os.listdir(root))
                   if os.path.exists(f"{root}/{w}/meta.json")] if os.path.isdir(root) else []
            return self._send(200, out)
        if method == "POST" and p == "/api/world":
            b, logs = self._json(), []
            meta = terrain.build(float(b["lat"]), float(b["lon"]), float(b.get("size", 500)), log=logs.append)
            return self._send(200, {**meta, "log": logs})
        m = re.fullmatch(r"/worlds/([0-9a-z_.-]+)/([a-z.]+)", p)
        if method == "GET" and m and m[2] in FILES and ".." not in m[1]:
            f = f"{DATA}/worlds/{m[1]}/{m[2]}"
            return self._send(200, open(f, "rb").read(), FILES[m[2]]) if os.path.exists(f) else self._send(404, {"error": "Not found"})
        if method == "GET" and p == "/api/robots":
            return self._send(200, robots.list_all())
        if method == "PUT" and p == "/api/robots":
            n = int(self.headers.get("Content-Length") or 0)
            if not 0 < n <= MAX_ZIP:
                raise ValueError("Zip must be under 300 MB")
            with tempfile.NamedTemporaryFile(suffix=".zip") as t:
                left = n
                while left:
                    chunk = self.rfile.read(min(left, 1 << 20))
                    if not chunk:
                        raise ValueError("Upload interrupted")
                    t.write(chunk)
                    left -= len(chunk)
                t.flush()
                return self._send(200, robots.install(t.name, os.path.basename(self.headers.get("X-Filename", "robot.zip"))))
        m = re.fullmatch(r"/api/robots/([0-9a-f]{10})", p)
        if method == "DELETE" and m:
            robots.delete(m[1])
            return self._send(200, {"ok": True})
        if method == "POST" and p == "/api/sim/start":
            b = self._json()
            return self._send(200, sim.start(str(b["world"]), str(b["robot"])))
        if method == "POST" and p == "/api/sim/stop":
            sim.stop()
            return self._send(200, sim.status())
        if method == "GET" and p == "/api/sim/log":
            return self._send(200, {"lines": sim.log_tail()})
        self._send(404, {"error": "Not found"})

    def _handle(self, method):
        try:
            self._route(method)
        except (ValueError, KeyError, json.JSONDecodeError) as e:
            self._send(400, {"error": str(e).strip("'") if not isinstance(e, KeyError) else f"Missing field {e}"})
        except Exception as e:
            traceback.print_exc()
            self._send(500, {"error": str(e)})

    def do_GET(self):
        self._handle("GET")

    def do_POST(self):
        self._handle("POST")

    def do_PUT(self):
        self._handle("PUT")

    def do_DELETE(self):
        self._handle("DELETE")


if __name__ == "__main__":
    port = int(os.environ.get("PORT", 8000))
    print(f"field-nav-sim API ({sim.DISTRO}) on :{port}", flush=True)
    ThreadingHTTPServer(("0.0.0.0", port), Handler).serve_forever()
