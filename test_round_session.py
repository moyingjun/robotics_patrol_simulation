import json
from http.server import ThreadingHTTPServer
from urllib.error import HTTPError
from urllib.request import Request, urlopen
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Barrier, Thread
import unittest
from unittest.mock import Mock, patch

from backend import round_session
from backend.archive_task_fallback import recover
from backend.round_session import Session, read
from backend.round_ledger import ledger
from backend.serve_session import Handler


class LifecycleTest(unittest.TestCase):
    def setUp(self):
        self.session = Session()
        self.rid = "w26717b_20261203T120000_abcdef01"
        self.session.publish("READY", "ready", run_id=self.rid, round_id="round-a")
        self.session.upstream = Mock(return_value={
            "run_id": self.rid, "patrol": {"state": "COMPLETED", "task_id": "a" * 32}
        })
        self.payload = {"round_id": "round-a", "scene": "qr"}

    def test_browser_bootstrap_and_stop_route_without_simulation(self):
        session = Session()
        session.request_stop = Mock()
        with ThreadingHTTPServer(("127.0.0.1", 0), Handler) as server:
            server.session = session
            worker = Thread(target=server.serve_forever, daemon=True)
            worker.start()
            try:
                base = f"http://127.0.0.1:{server.server_port}"
                with urlopen(base, timeout=3) as response:
                    self.assertIn(b"/round-session.js", response.read())
                with urlopen(base + "/api/round/session", timeout=3) as response:
                    self.assertEqual(json.load(response)["state"], "STARTING")
                with urlopen(base + "/round-session.js", timeout=3) as response:
                    self.assertIn(b'from "./static/rack-labels.js"', response.read())
                with urlopen(base + "/static/rack-labels.js", timeout=3) as response:
                    self.assertEqual(response.status, 200)
                    self.assertEqual(response.headers.get_content_type(), "text/javascript")
                    path = Path(__file__).parent / "frontend/session/static/rack-labels.js"
                    self.assertEqual(response.read(), path.read_bytes())
                with self.assertRaises(HTTPError) as denied:
                    urlopen(base + "/static/mapview.js", timeout=3)
                self.assertEqual(denied.exception.code, 503)
                stop = Request(base + "/api/round/stop", data=b"{}", headers={"Origin": base})
                with urlopen(stop, timeout=3) as response:
                    self.assertEqual(response.status, 202)
                self.assertTrue(session.halt.is_set())
                session.request_stop.assert_called_once()
            finally:
                server.shutdown()
                worker.join()


    def test_concurrent_next_accepts_one(self):
        barrier = Barrier(2)
        results = []

        def submit():
            barrier.wait()
            try:
                self.session.next(self.payload)
                results.append("accepted")
            except ValueError:
                results.append("rejected")

        with patch.object(round_session, "Thread") as worker:
            clients = [Thread(target=submit) for _ in range(2)]
            for client in clients:
                client.start()
            for client in clients:
                client.join()
            self.assertCountEqual(results, ["accepted", "rejected"])
            worker.assert_called_once()
        self.assertEqual(self.session.snapshot()["state"], "ARCHIVING")
        with self.session.admit("POST") as allowed:
            self.assertFalse(allowed)

    def test_active_and_paused_tasks_are_ineligible(self):
        for state in ({"state": "RUNNING"}, {"state": "STOPPED", "home_paused": True}):
            self.session.upstream.return_value["patrol"].update(state)
            with self.assertRaisesRegex(ValueError, "等待任务"):
                self.session.next(self.payload)
        with self.session.admit("POST"):
            with self.assertRaisesRegex(ValueError, "尚未结束"):
                self.session.next(self.payload)

    def test_failed_cleanup_blocks_retry_and_stop_cancels_admission(self):
        self.session.publish("FAILED", "unsafe", recovery_allowed=False)
        with self.assertRaisesRegex(ValueError, "收栈回执"):
            self.session.next(self.payload)
        self.session.publish("READY", "ready")
        self.session.halt.set()
        with self.session.admit("POST") as allowed:
            self.assertFalse(allowed)

    def test_history_uses_bound_inventory_and_station_photos(self):
        with TemporaryDirectory() as tmp:
            run = Path(tmp) / self.rid
            task = "d" * 32
            folder = run / "tasks" / task
            raw = folder / "patrol/raw"
            raw.mkdir(parents=True)
            old, latest = "A1-L1-C1", "A1-L1-C2"
            jpg = task + "_obs_A1_01_000.jpg"
            (raw / jpg).write_bytes(b"station photo fixture")
            inventory = {"run_id": run.name, "task_id": task, "slots": [
                {"slot_id": old, "stations": ["obs_A1"], "last_decidable_sim": 2},
                {"slot_id": latest, "stations": ["obs_A1"], "last_decidable_sim": 3,
                 "verification_w268": {"qr_id": "BIN-101", "color": "blue"}},
            ]}
            (folder / "inventory.json").write_text(json.dumps(inventory))
            windows = [{"ok": True, "station": "obs_A1", "target_slots": [latest],
                        "raw_files": ["../unexpected.jpg", jpg]}]
            (folder / "patrol/observations.json").write_text(json.dumps(windows))
            snapshot, photos = ledger(run, task)
            self.assertEqual([row["slot_id"] for row in snapshot["slots"]], [latest, old])
            row = snapshot["slots"][0]
            self.assertEqual(row["verification"]["qr_id"], "BIN-101")
            self.assertEqual(photos[(latest, row["photo"]["capture_id"])], raw / jpg)
            self.assertIsNone(snapshot["slots"][1]["photo"])


    def test_abrupt_close_creates_conservative_brief(self):
        with TemporaryDirectory() as tmp:
            run = Path(tmp) / self.rid
            (run / "control").mkdir(parents=True)
            task_id = "f" * 32
            status = {"task_id": task_id, "state": "RUNNING", "engine_alive": True,
                      "stations": {"obs_B1": "NAVIGATING"}}
            (run / "control/patrol_status.json").write_text(json.dumps(status))
            self.assertTrue(recover(run))
            result = read(run / "tasks" / task_id / "acceptance_brief.json")
            self.assertEqual(result["task_state"], "FAILED")
            self.assertEqual(result["home"], "UNCONFIRMED")
            self.assertEqual(result["report_status"], "FAILED")
            self.assertEqual(result["counts"]["unobserved"], 16)
            self.assertEqual(result["skipped"], {"obs_B1": "NAVIGATING"})
            self.assertFalse(recover(run))


if __name__ == "__main__":
    unittest.main()

