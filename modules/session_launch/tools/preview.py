"""Two isolated browser modes; no robotics stack or historical writes."""
from copy import deepcopy
from http.server import ThreadingHTTPServer
import importlib.util
import re
from math import hypot
from pathlib import Path
import sys
from time import monotonic
from urllib.parse import urlsplit
from uuid import uuid4

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'host'))
from autonomy_gateway import Autonomy, base, previous, SLOTS_ROUTE  # noqa: E402
from live_routes import PHOTO_ROUTE, install  # noqa: E402
from recheck_flow import RecheckFlow  # noqa: E402

spec = importlib.util.spec_from_file_location('archive_fixture', ROOT.parent / 'obstacles_and_voice/tools/preview.py')
archive = importlib.util.module_from_spec(spec)
spec.loader.exec_module(archive)


class Archive(Autonomy, previous.Presentation, archive.Handler):
    archived_evidence = True
    evidence_origin = 'ARCHIVE'


class RoundArchive(Archive):
    def do_POST(self):
        self.close_connection = True
        return self.write({"ok": False, "error": "历史运行只读"}, status=405)


class RoundFixture(archive.Fixture):
    def __init__(self, run):
        self.run = run
        self.map_document = archive.load("map.json")
        self.document = archive.Catalog().build_context(self.map_document, self.map_document["version"])
        self.document["scene"] = "formal"
        self.patrol = archive.load("control/patrol_status.json")
        self.reports = base.list_reports(run)
        self.pose = archive.load("telemetry/latest.json").get("pose")
        self.obstacle = {"status": "IDLE", "active": False, "timeline": []}

    def status(self, *, placement=False):
        status = super().status(placement=False)
        status["source"] = "ARCHIVE"
        return status


class MockFixture(archive.Fixture):
    run = ROOT / 'mock_fixture_only'
    entity = 'mock_pallet'

    def __init__(self):
        super().__init__()
        self.document = deepcopy(self.document)
        self.document['run_id'] = self.run.name
        self.document['scene'] = 'mock'
        self.task_id = uuid4().hex
        self.active_task = self.task_id
        self.simulated_receipts = {}
        self.rows = {slot['slot_id']: ('UNOBSERVED', 'NOT_OBSERVED') for slot in self.document['slots']}
        self.rows.update({'A1-L1-C1': ('REVIEW_REQUIRED', 'NO_MARKER'),
                          'A1-L1-C2': ('REVIEW_REQUIRED', 'OCCLUDED'),
                          'A1-L2-C1': ('EMPTY', 'EMPTY_MARKER'), 'A1-L2-C2': ('EMPTY', 'EMPTY_MARKER')})

    def status(self, *, placement=False):
        result = super().status(placement=placement)
        result['run_id'] = self.run.name
        result['patrol'] = {**self.patrol, 'task_id': self.active_task}
        result['reports'] = [{'source': 'MOCK', 'run_id': self.run.name, 'task_id': self.active_task,
                              'mode': 'PATROL', 'state': 'COMPLETED'}]
        result['obstacle'] = {**self.obstacle, 'entity': self.entity}
        result['telemetry']['run_id'] = self.run.name
        if not placement:
            result['telemetry']['source'] = 'MOCK'
        return result

    def snapshot(self, status, context):
        return {'schema': 'w26718.slot_observations.v1', 'source': 'MOCK',
                'run_id': self.run.name, 'task_id': self.active_task,
                'slots': [{'slot_id': slot, 'status': state, 'reason': reason, 'color': {},
                           'observation': None, 'recognition': {}, 'photo': None}
                          for slot, (state, reason) in self.rows.items()]}

    def planner(self, stations, draft):
        points = [[self.pose['x_mm'] / 1000, self.pose['y_mm'] / 1000]]
        points += [row['pose_m'][:2] for ident in stations for row in self.document['stations']
                   if row['internal_id'] == ident]
        points.append([self.document['home'][key] / 1000 for key in ('x_mm', 'y_mm')])
        legs = [{'index': idx + 1, 'status': 'MOCK', 'role': 'HOME' if idx == len(stations) else 'VISIT',
                 'path': [start, end], 'length_m': hypot(end[0]-start[0], end[1]-start[1])}
                for idx, (start, end) in enumerate(zip(points, points[1:]))]
        receipt = {**draft, 'task_id': uuid4().hex, 'preview_id': uuid4().hex,
                   'phase': 'PREVIEW', 'generation': 1, 'mode': 'PATROL', 'return_home': True,
                   'map_version': self.document['map_digest'], 'legs': legs,
                   'length_m': sum(leg['length_m'] for leg in legs)}
        self.simulated_receipts = {receipt['preview_id']: (tuple(stations), receipt, monotonic() + 90)}
        return {'ok': True, 'preview': receipt}

    def accept(self, stations, receipt):
        stored = self.simulated_receipts.pop(receipt['preview_id'], None)
        if not stored or tuple(stations) != stored[0] or monotonic() >= stored[2]:
            return {'ok': False, 'error': 'MOCK 预览已失效'}
        self.active_task = receipt['task_id']
        return {'ok': True, 'task_id': receipt['task_id']}


class Mock(Archive):
    evidence_origin = 'MOCK'

    def make_flow(self):
        bench = self.bench
        return RecheckFlow(origin='MOCK', status=self.response_status, context=bench.context_payload,
                           snapshot=bench.snapshot, preview=bench.planner, start=bench.accept)

    def response_status(self):
        status = super().response_status()
        status['slot_source'] = 'MOCK'
        return status

    def recheck_snapshot(self, status, context):
        return self.bench.snapshot(status, context)

    def do_GET(self):
        path = urlsplit(self.path).path
        if self.local() and path == SLOTS_ROUTE:
            return self.write(self.bench.snapshot(self.response_status(), self.bench.context_payload()))
        if self.local() and (path == PHOTO_ROUTE or path.startswith(('/api/w2/reports', '/api/w2/evidence/'))):
            return self.write({'error': 'MOCK 不提供实际照片或巡检报告'}, status=404)
        return super().do_GET()

    def on_obstacle(self, payload):
        if payload.get('op') == 'remove' and payload.get('entity') != self.bench.entity:
            return {'ok': False, 'source': 'MOCK', 'error': 'MOCK 障碍已变化，请重新选择。'}
        def grid():
            return {**archive.load('telemetry/map.json'), 'run_id': self.bench.run.name}
        answer = self.obstacle_gate.perform(payload, lambda: self.bench.status(placement=True),
                self.bench.context_payload, grid, self.bench.fake_actuation)
        if answer.get('ok') and payload.get('op') == 'spawn':
            x, y = self.bench.obstacle['pose_map']
            self.bench.obstacle['pose_world'] = [round(x-2.6, 3), y]
        return {**answer, 'source': 'MOCK'}


def main(mode, run_id=None):
    if mode == "archive" and run_id:
        if not re.fullmatch(r"[A-Za-z0-9_-]{1,120}", run_id):
            raise ValueError("无效运行编号")
        run = ROOT / "runs" / run_id
        if not (run / "launcher_result.json").is_file():
            raise ValueError("只能打开已归档的运行")
        archive.RUN = run
        cls, fixture, port = RoundArchive, lambda: RoundFixture(run), 8925
    else:
        cls, fixture, port = (Mock, MockFixture, 8926) if mode == "mock" else (Archive, archive.Fixture, 8925)
    base.PORT = port
    base.ORIGIN = f'http://127.0.0.1:{port}'
    cls.bench = fixture()
    install(cls)
    with ThreadingHTTPServer(('127.0.0.1', port), cls) as server:
        server.daemon_threads = True
        print(f'W2.67-22 {mode.upper()} :{port} (no ROS/Gazebo)', flush=True)
        server.serve_forever()


if __name__ == '__main__':
    if (len(sys.argv) not in (2, 3) or sys.argv[1] not in ("mock", "archive")
            or (len(sys.argv) == 3 and sys.argv[1] != "archive")):
        raise SystemExit("expected mock or archive [run_id]")
    main(*sys.argv[1:])
