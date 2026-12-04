"""Keep one browser origin while the existing launcher owns each simulation run."""
from contextlib import contextmanager
import json
import os
from pathlib import Path
import re
import subprocess
import sys
from threading import Event, Lock, Thread
from time import monotonic, sleep
from urllib.request import urlopen
from uuid import uuid4

ROOT = Path(__file__).resolve().parents[1]
STACK = ROOT / "modules/session_launch"
EVIDENCE = STACK / "evidence"
CURRENT = EVIDENCE / "current_run.json"
HALT = EVIDENCE / "session.stop"
HOST = ROOT / "modules/patrol_integration/integration/host"
sys.path[:0] = [str(HOST), str(HOST.parent / "tools")]
from acceptance_brief import brief, read, write
from api_proxy import Handler as Proxy

sys.path.insert(0, str(ROOT / "modules/warehouse_scenarios"))
from round_stock import validate_edit

SCENES = ("qr", "qr-anomaly", "qr-backup", "qr-random", "stock")
TERMINAL = {"COMPLETED", "INCOMPLETE", "FAILED", "STOPPED", "ABORTED_SAFE_HOME"}
RUN = re.compile(r"w26717b_\d{8}T\d{6}_[a-f0-9]{8}")
TASK = re.compile(r"[a-f0-9]{32}")
TASK_FILES = {"brief": "acceptance_brief.md", "report": "report.md"}


def clean_receipt(stop, rid):
    return (stop.get("run_id") == rid and stop.get("stop_phase") == "STOPPED_SETTLED"
            and stop.get("stop_ok") is True and stop.get("lock_released") is True
            and stop.get("remaining_token_pids") == []
            and stop.get("cleanup_failure") is None and stop.get("cleanup_stop_error") is None
            and stop.get("listeners_after") == {"gateway": [], "proxy": []})



class Session:
    def __init__(self, port=18944):
        self.port = port
        self.id = uuid4().hex
        self.lock = Lock()
        self.operation = Lock()
        self.halt = Event()
        self.process = None
        self.mutations = 0
        self.mutation_seq = 0
        self.view = {"session_id": self.id, "state": "STARTING", "message": "正在启动仿真"}

    def publish(self, state, message, **fields):
        with self.lock:
            self.view = {**self.view, "state": state, "message": message, **fields}

    def snapshot(self):
        with self.lock:
            return dict(self.view)

    def upstream(self, path):
        with urlopen(f"http://127.0.0.1:{self.port}{path}", timeout=3) as response:
            return json.load(response)

    def next(self, payload):
        scene = payload.get("scene")
        if scene not in SCENES:
            raise ValueError("请选择有效场景")
        edit = validate_edit(payload.get("edit")) if scene == "stock" else None
        seed = payload.get("seed")
        if seed is not None and (scene != "qr-random" or type(seed) is not int
                                 or not 0 <= seed <= 4294967295):
            raise ValueError("随机种子需为 0 至 4294967295 的整数")
        with self.lock:
            current = self.view
            seq = self.mutation_seq
            if current["state"] not in {"READY", "FAILED"} or self.halt.is_set() or self.mutations:
                raise ValueError("当前轮次正在切换或有控制请求尚未结束")
            if payload.get("round_id") != current.get("round_id"):
                raise ValueError("轮次已变化，请刷新操作")
            if current["state"] == "FAILED" and current.get("recovery_allowed") is not True:
                raise ValueError("收栈回执未通过，需先排查 STOP 与残留进程")
        if current["state"] == "READY":
            status = self.upstream("/api/w2/status")
            patrol = status.get("patrol") or {}
            if (status.get("run_id") != current.get("run_id")
                    or patrol.get("state") not in TERMINAL or not patrol.get("task_id")
                    or patrol.get("engine_alive") is True or patrol.get("home_paused") is True):
                raise ValueError("请等待任务结束并保存结果")
        with self.lock:
            if (self.view is not current or self.mutation_seq != seq
                    or self.mutations or self.halt.is_set()):
                raise ValueError("轮次或控制状态已变化，请刷新操作")
            self.view = {**current, "state": "ARCHIVING", "message": "正在安全收栈并保存上一轮"}
        Thread(target=self.rotate, args=(scene, seed, edit), daemon=True).start()

    @contextmanager
    def admit(self, method):
        with self.lock:
            allowed = self.view["state"] == "READY" and not self.halt.is_set()
            if allowed and method == "POST":
                self.mutations += 1
                self.mutation_seq += 1
        try:
            yield allowed
        finally:
            if allowed and method == "POST":
                with self.lock:
                    self.mutations -= 1

    def request_stop(self):
        record = read(CURRENT)
        if record.get("state") not in {"STARTING", "ACTIVE"}:
            return
        rid = record.get("run_id", "")
        if RUN.fullmatch(rid) and rid == self.snapshot().get("run_id"):
            flag = EVIDENCE / f"stop.{rid}"
            if record.get("stop_flag") == str(flag):
                flag.touch()

    def close_round(self):
        process = self.process
        if process is None:
            return
        # On early shutdown the launcher may still be publishing its new identity.
        deadline = monotonic() + 3
        while process.poll() is None and not self.snapshot().get("run_id") and monotonic() < deadline:
            record = read(CURRENT)
            rid = record.get("run_id")
            if rid and rid != self.previous_run and record.get("state") in {"STARTING", "ACTIVE"}:
                self.bind(record)
                break
            sleep(.1)
        self.request_stop()
        if process.poll() is None and not self.snapshot().get("run_id"):
            process.terminate()
        try:
            process.wait(timeout=200)
        except subprocess.TimeoutExpired:
            process.terminate()
            process.wait(timeout=160)
        self.process = None
        rid = self.snapshot().get("run_id")
        if not rid:
            return
        archive = STACK / "runs" / rid
        stop = read(STACK / "logs" / rid / "stop.json")
        result = read(archive / "launcher_result.json")
        if result.get("run_id") != rid:
            raise RuntimeError("运行证据归档缺失")
        metadata = read(EVIDENCE / "rounds" / f"{rid}.json")
        if metadata.get("run_id") == rid:
            write(archive / "round.json", json.dumps(metadata, ensure_ascii=False, indent=2) + "\n")
        # 进程退出后还要验证同一运行的停稳、控制锁释放和资源清理回执。
        if not clean_receipt(stop, rid):
            raise RuntimeError(f"旧运行安全收栈未确认（{stop.get('stop_phase') or '缺少 STOP 回执'}）")
        report = STACK / "reports" / rid / "report_zh.md"
        fallback = archive / "collector_fallback/report_zh.md"
        if not (report.is_file() or fallback.is_file()):
            raise RuntimeError("Collector 报告和兜底简报均未生成")

    def bind(self, record):
        rid = record.get("run_id", "")
        if not RUN.fullmatch(rid):
            raise RuntimeError("启动器运行身份无效")
        with self.lock:
            self.view["run_id"] = rid
            metadata = {key: self.view[key] for key in ("session_id", "round_id", "run_id", "scene", "seed")}
        directory = EVIDENCE / "rounds"
        directory.mkdir(exist_ok=True)
        write(directory / f"{rid}.json", json.dumps(metadata, ensure_ascii=False))

    def start_round(self, scene, seed, edit=None):
        # 保留旧运行编号，轮询时才能区分新启动器写出的身份和旧回执。
        self.previous_run = read(CURRENT).get("run_id")
        self.publish("STARTING", "正在加载场景并初始化定位、导航和相机",
                     round_id=uuid4().hex, run_id=None, scene=scene, seed=seed, recovery_allowed=False)
        if self.halt.is_set():
            return
        env = {**os.environ, "W26717B_GATEWAY_PORT": str(self.port - 1),
               "W26717B_PROXY_PORT": str(self.port), "W26717B_STACK_SECONDS": "3600"}
        if scene == "stock":
            env["W268_STOCK_EDIT"] = json.dumps(edit or {"slot":"A1-L1-C1","identity":"BIN-101"})
        if seed is not None:
            env["W268_SCENE_SEED"] = str(seed)
        elif scene == "qr-random":
            env.pop("W268_SCENE_SEED", None)
        self.process = subprocess.Popen(
            ["bash", str(STACK / "run_integrated.sh"), "stack-only", scene], cwd=ROOT, env=env)
        deadline = monotonic() + 520
        failed_checks = []
        while not self.halt.wait(.5) and not HALT.exists():
            record = read(CURRENT)
            rid = record.get("run_id")
            if rid and rid != self.previous_run and not self.snapshot()["run_id"]:
                self.bind(record)
            if self.process.poll() is not None:
                raise RuntimeError(f"仿真启动器退出（{self.process.returncode}），查看本轮 stage.log")
            if rid and rid == self.snapshot()["run_id"] and record.get("state") == "ACTIVE":
                self.publish("CHECKING", "正在验证 HOME、Nav2、STOP 链和新鲜相机帧")
                try:
                    gate = self.upstream("/api/w2/readiness?mode=AUTO_PATROL")
                    failed_checks = [row["check"] for row in gate.get("checks", []) if row.get("blocks")]
                    status = self.upstream("/api/w2/status")
                    robot = status.get("robot") or {}
                    pose = robot.get("pose") or {}
                    home = (type(pose.get("x_mm")) in (float, int) and type(pose.get("y_mm")) in (float, int)
                            and abs(pose["x_mm"]) <= 200 and abs(pose["y_mm"]) <= 200)
                    camera_fresh = any(row.get("check") == "camera" and row.get("state") == "PASS"
                                       for row in gate.get("checks", []))
                    # 状态和预检必须同时属于这次运行。HOME、相机和全部门槛通过后才开放巡检。
                    if (gate.get("run_id") == status.get("run_id") == rid
                            and status.get("source") == "LIVE" and camera_fresh
                            and gate.get("status") == "READY" and not failed_checks and home
                            and not self.halt.is_set()):
                        if os.environ.get("W2682_TEST_FAIL_SCENE") == scene:
                            raise RuntimeError("验收注入：新场景初始化失败（拒绝 READY）")
                        self.publish("READY", "新轮次已就绪")
                        return
                    if not home:
                        failed_checks.append("HOME 位姿")
                except (OSError, ValueError):
                    pass
            if monotonic() >= deadline:
                raise RuntimeError("启动预检超时：" + ("、".join(failed_checks) or "缺少运行回执"))
        self.close_round()

    def rotate(self, scene, seed=None, edit=None):
        # 旧轮收尾与新轮启动持有同一把操作锁，避免重复请求并发启动。
        with self.operation:
            self.rotate_locked(scene, seed, edit)

    def rotate_locked(self, scene, seed=None, edit=None):
        try:
            self.close_round()
        except (OSError, RuntimeError, subprocess.TimeoutExpired) as error:
            self.publish("FAILED", str(error), recovery_allowed=False)
            return
        if self.halt.is_set():
            return
        try:
            self.start_round(scene, seed, edit)
        except (OSError, RuntimeError) as error:
            self.publish("STOPPING", f"{error}。正在安全收栈")
            try:
                self.close_round()
                # 只有失败的运行也完成安全收尾，工作台才允许重新尝试换轮。
                self.publish("FAILED", str(error), recovery_allowed=True)
            except (OSError, RuntimeError, subprocess.TimeoutExpired) as close_error:
                self.publish("FAILED", f"{error}。{close_error}", recovery_allowed=False)

