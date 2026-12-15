"""Browser entry point for the round supervisor."""
from backend.round_session import (EVIDENCE, HALT, ROOT, RUN, STACK, TASK, TASK_FILES,
                           CURRENT, SCENES, Proxy, Session, clean_receipt, read)
import argparse
import fcntl
from functools import lru_cache
from http.server import ThreadingHTTPServer
import json
import re
from pathlib import Path
import signal
import subprocess
import sys
from threading import Thread
from urllib.parse import parse_qs, urlsplit

from backend.round_ledger import ledger
from modules.warehouse_scenarios.round_stock import catalog as stock_catalog

FRONTEND = ROOT / "frontend"

TERMINAL_HTML = b"""<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<title>Warehouse Patrol | W2.68.2</title><body style="background:#111827;color:#eee;font:16px system-ui;margin:36px">
<h1>&#20179;&#20648;&#24033;&#26816;</h1><div id="round-session"></div>
<script type="module" src="/round-session.js"></script></body></html>"""


@lru_cache(maxsize=12)
def archived_ledger(archive, task):
    return ledger(archive, task)


# 已经归档的轮次从独立目录读取，活动数据只针对当前运行查询。
def archive_for(rid, state):
    if not RUN.fullmatch(rid):
        return None
    archive = STACK / "runs" / rid
    if read(archive / "launcher_result.json").get("run_id") == rid:
        return archive
    if state.get("state") == "READY" and rid == state.get("run_id"):
        live = read(CURRENT).get("live")
        if live and Path(live).name == rid:
            return Path(live)
    return None


def history(state):
    records = []
    for entry in sorted((EVIDENCE / "rounds").glob("*.json"), reverse=True):
        row = read(entry)
        rid = row.get("run_id", "")
        archive = archive_for(rid, state)
        if archive is None:
            continue
        stop = read(STACK / "logs" / rid / "stop.json")
        archived = read(archive / "launcher_result.json")
        tasks = []
        for folder in (archive / "tasks").glob("*"):
            if not TASK.fullmatch(folder.name):
                continue
            data = read(folder / "acceptance_brief.json")
            if (data.get("run_id"), data.get("task_id")) == (rid, folder.name):
                inventory = read(folder / "inventory.json")
                if (inventory.get("run_id"), inventory.get("task_id")) == (rid, folder.name):
                    data["misplaced"] = sum(
                        bool({"WRONG_SLOT", "WRONG_RACK"} & set((slot.get("verification_w268") or {}).get("flags", [])))
                        for slot in inventory.get("slots", [])
                    )
                tasks.append(data)
        tasks.sort(key=lambda task: task.get("generated_at", ""), reverse=True)
        report = STACK / "reports" / rid / "report_zh.md"
        fallback = archive / "collector_fallback/report_zh.md"
        records.append({**row, "tasks": tasks, "archived": bool(archived),
                        "scene_result": read(archive / "derived/round_scene.json"),
                        "report": report.is_file() or fallback.is_file(),
                        "clean_shutdown": clean_receipt(stop, rid) if archived else None})
    return records


# 会话和历史接口由工作台后端处理，巡检与遥测请求沿用本地仿真网关。
class Handler(Proxy):
    def reply(self, data, code=200):
        self.respond(json.dumps(data, ensure_ascii=False).encode(), code, "application/json; charset=utf-8")

    def read_payload(self):
        if self.headers.get("Transfer-Encoding") or len(self.headers.get_all("Content-Length", [])) != 1:
            raise ValueError("请求格式无效")
        size = int(self.headers["Content-Length"])
        if not 0 < size <= 4096:
            raise ValueError("请求大小无效")
        self.connection.settimeout(4)
        raw = self.rfile.read(size)
        payload = json.loads(raw)
        if len(raw) != size or not isinstance(payload, dict):
            raise ValueError("请求内容无效")
        return payload

    def artifact(self, path, mime):
        if not path.is_file():
            return self.reply({"error": "没有可用的归档文件"}, 404)
        self.respond(path.read_bytes(), 200, mime)

    def do_GET(self):
        if not self.request_valid("GET"):
            return
        parsed = urlsplit(self.path)
        path = parsed.path
        state = self.server.session.snapshot()
        if path == "/defense-panel.js":
            return self.artifact(FRONTEND / "defense-panel.js", "text/javascript; charset=utf-8")
        if path == "/defense.css":
            return self.artifact(FRONTEND / "defense.css", "text/css; charset=utf-8")
        if path == "/guide/":
            return self.artifact(FRONTEND / "guide/warehouse-guide.html", "text/html; charset=utf-8")
        if re.fullmatch(r"/guide/(warehouse-guide\.css|gazebo-signs-(north|south)\.png|(box|qr)-(101|104|106|109)\.png)", path):
            mime = "text/css; charset=utf-8" if path.endswith(".css") else "image/png"
            return self.artifact(FRONTEND / path.lstrip("/"), mime)
        if path == "/round-session.js":
            return self.artifact(FRONTEND / "round-session.js", "text/javascript; charset=utf-8")
        if path == "/static/rack-labels.js":
            return self.artifact(FRONTEND / "session/static/rack-labels.js", "text/javascript; charset=utf-8")
        if path == "/api/round/session":
            return self.reply(state)
        if path == "/api/round/catalog":
            return self.reply(stock_catalog())
        if path == "/api/round/history":
            return self.reply(history(state))
        parts = path.split("/")
        if parts[:3] == ["", "api", "round"] and len(parts) >= 5:
            rid, action = parts[3:5]
            archive = archive_for(rid, state)
            if archive:
                if action == "report" and len(parts) == 5:
                    report = STACK / "reports" / rid / "report_zh.md"
                    return self.artifact(report if report.is_file() else archive / "collector_fallback/report_zh.md",
                                         "text/plain; charset=utf-8")
                if len(parts) == 6 and TASK.fullmatch(parts[5]):
                    task = parts[5]
                    if action in TASK_FILES:
                        return self.artifact(archive / "tasks" / task / TASK_FILES[action], "text/plain; charset=utf-8")
                    if action in {"slots", "photo"}:
                        snapshotter = archived_ledger if archive.parent == STACK / "runs" else ledger
                        snapshot, photos = snapshotter(archive, task)
                        if action == "slots":
                            return self.reply(snapshot)
                        query = parse_qs(parsed.query)
                        key = (query.get("slot", [""])[0], query.get("capture", [""])[0])
                        if key in photos:
                            return self.artifact(photos[key], "image/jpeg")
            return self.reply({"error": "归档不存在"}, 404)
        if path == "/" and state["state"] != "READY":
            return self.respond(TERMINAL_HTML, 200, "text/html; charset=utf-8")
        with self.server.session.admit("GET") as allowed:
            if allowed:
                return self.forward("GET")
        self.reply({"error": state["message"]}, 503)

    def do_POST(self):
        if not self.request_valid("POST"):
            return
        path = urlsplit(self.path).path
        session = self.server.session
        if path in {"/api/round/next", "/api/round/stop"}:
            try:
                payload = self.read_payload()
                if path.endswith("/next"):
                    session.next(payload)
                else:
                    session.halt.set()
                    session.request_stop()
            except (ValueError, OSError) as error:
                return self.reject(str(error), 409)
            return self.reply({"ok": True}, 202)
        if path == "/api/w2/stop":
            return self.forward("POST")
        with session.admit("POST") as allowed:
            if allowed:
                return self.forward("POST")
        self.reject("轮次正在切换，控制请求未受理", 409)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("scene", choices=SCENES, nargs="?", default="qr")
    parser.add_argument("--port", type=int, default=8944)
    parser.add_argument("--upstream", type=int, default=18944)
    parser.add_argument("--open-browser", action="store_true")
    args = parser.parse_args()
    EVIDENCE.mkdir(parents=True, exist_ok=True)
    with (EVIDENCE / "session.lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise SystemExit("已有工作台在运行")
        HALT.unlink(missing_ok=True)
        session = Session(args.upstream)
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, lambda *_: session.halt.set())
        Handler.target_port = args.upstream
        with ThreadingHTTPServer(("0.0.0.0", args.port), Handler) as service:
            service.session = session
            Thread(target=service.serve_forever, daemon=True).start()
            print(f"工作台 http://127.0.0.1:{args.port}/", flush=True)
            if args.open_browser:
                try:
                    subprocess.Popen(["cmd.exe", "/d", "/c", "start", "", f"http://127.0.0.1:{args.port}/"])
                except OSError as error:
                    print(f"请从浏览器手动打开工作台：{error}", file=sys.stderr)
            session.rotate(args.scene)
            try:
                while not session.halt.wait(.25) and not HALT.exists():
                    state = session.snapshot()
                    if state["state"] == "READY" and session.process and session.process.poll() is not None:
                        try:
                            session.close_round()
                            session.publish("FAILED", "仿真进程意外退出，已收栈", recovery_allowed=True)
                        except (OSError, RuntimeError, subprocess.TimeoutExpired) as error:
                            session.publish("FAILED", f"仿真进程意外退出：{error}", recovery_allowed=False)
            finally:
                session.halt.set()
                session.request_stop()
                with session.operation:
                    try:
                        session.close_round()
                    except (OSError, RuntimeError, subprocess.TimeoutExpired) as error:
                        print(f"安全收尾未确认：{error}", file=sys.stderr)
                        raise SystemExit(1)
                service.shutdown()


if __name__ == "__main__":
    main()

