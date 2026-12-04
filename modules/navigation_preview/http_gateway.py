"""Local same-origin transport for the single-page Phase A candidate."""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import sys
from urllib.parse import urlsplit

from shared import HERE, PORT, read_json, rpc

DEST=Path(sys.argv[1])
ORIGIN=f"http://127.0.0.1:{PORT}"
ASSETS={"/":("index.html","text/html; charset=utf-8"),
        "/app.mjs":("app.mjs","text/javascript; charset=utf-8"),
        "/map-transform.mjs":("map-transform.mjs","text/javascript; charset=utf-8"),
        "/style.css":("style.css","text/css; charset=utf-8")}
API={"/api/draft":"draft","/api/preview":"preview","/api/confirm":"confirm",
     "/api/pause":"pause","/api/stop":"stop","/api/test-obstacle":"obstacle","/api/finish":"finish"}


def live():
    run=Path((DEST/"live.path").read_text().strip())
    if run.name!=DEST.name or not run.parent.name.startswith("w213a-"):
        raise ValueError("unexpected isolated run")
    return run


class Handler(BaseHTTPRequestHandler):
    def local(self):
        return self.headers.get("Host")==f"127.0.0.1:{PORT}"

    def write(self,body,kind="application/json; charset=utf-8",status=200):
        if isinstance(body,dict):
            body=json.dumps(body,ensure_ascii=False).encode()
        self.send_response(status)
        self.send_header("Content-Type",kind)
        self.send_header("Content-Length",str(len(body)))
        self.send_header("Cache-Control","no-store")
        self.send_header("Content-Security-Policy","default-src 'self'; script-src 'self'; frame-ancestors 'none'")
        self.send_header("X-Content-Type-Options","nosniff")
        self.end_headers()
        try:
            self.wfile.write(body)
        except OSError:
            pass

    def do_GET(self):
        if not self.local():
            return self.write({},status=403)
        path=urlsplit(self.path).path
        if path in ASSETS:
            name,kind=ASSETS[path]
            return self.write((HERE/name).read_bytes(),kind)
        if path=="/favicon.ico":
            return self.write(b"",status=204)
        public={"/api/state":("state.json","application/json"),
                "/api/map":("map.json","application/json"),"/api/camera":("camera.jpg","image/jpeg")}
        if path not in public:
            return self.write({},status=404)
        try:
            name,kind=public[path]
            run=live()
            if path=="/api/camera":
                state=read_json(run/"state.json")
                if state.get("camera_stamp") is None:
                    raise OSError("camera not current")
            return self.write((run/name).read_bytes(),kind)
        except (OSError,ValueError):
            return self.write({"phase":"offline","notice":"正在等待本次仿真数据。"},status=503)

    def do_POST(self):
        if not self.local() or self.headers.get("Origin")!=ORIGIN:
            return self.write({},status=403)
        path=urlsplit(self.path).path
        if path not in API or not self.headers.get("Content-Type","").startswith("application/json"):
            return self.write({},status=404)
        try:
            size=int(self.headers.get("Content-Length","0"))
            if not 0<size<=7000:
                return self.write({"error":"请求格式无效。"},status=400)
            body=json.loads(self.rfile.read(size))
            run=live()
            if not isinstance(body,dict) or body.get("run_id")!=run.name:
                return self.write({"error":"运行实例不匹配。"},status=409)
            if API[path]=="finish":
                (run/"control/finalize").touch()
                return self.write({"ok":True})
            answer=rpc(run/"operator.sock",{**body,"op":API[path]},timeout=29)
            return self.write(answer,status=200 if answer.get("ok") else 409)
        except (OSError,ValueError):
            return self.write({"error":"操作暂不可用，请检查现场状态。"},status=503)


with ThreadingHTTPServer(("127.0.0.1",PORT),Handler) as server:
    server.daemon_threads=True
    server.serve_forever()
