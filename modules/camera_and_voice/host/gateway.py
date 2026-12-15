"""W2.67-21 read-only presentation additions; all control routes remain W2.67-19."""
from pathlib import Path
import io
import re
import sys
import wave
from urllib.parse import parse_qs, urlsplit

ROUND = Path(__file__).resolve().parents[1]
PREVIOUS = ROUND.parent / 'obstacles_and_voice'
sys.path.insert(0, str(PREVIOUS / 'host'))
import live_server as baseline  # noqa: E402
from live_routes import BASE_WEB, asset_type, sprint_page  # noqa: E402
from observations import public_status  # noqa: E402

WEB = ROUND / 'web/static'
ASSETS = {name: WEB / name for name in (
    'app.js', 'telemetry.js', 'voice-panel.js', 'provenance.mjs', 'audition.mjs',
    'camera-view.mjs', 'patrol-summary.js', 'task-results.js', 'convergence.css',
)}
# Shared display-only names; keep the standalone camera workbench compatible.
ASSETS['rack-labels.js'] = ROUND.parents[1] / 'frontend/session/static/rack-labels.js'
SAMPLE = ROUND / 'web/audio/mandarin-audition.wav'
SAMPLE_ROUTE = '/api/voice/sample.wav'
RUN_ID = re.compile(r'[a-zA-Z0-9_-]{1,120}')


def valid_sample(data):
    if len(data) > 2_000_000:
        raise ValueError('invalid sample size')
    with wave.open(io.BytesIO(data), 'rb') as audio:
        frames = audio.getnframes()
        if not 0 < frames <= 15 * audio.getframerate():
            raise ValueError('invalid sample duration')
        if len(audio.readframes(frames)) != frames * audio.getsampwidth() * audio.getnchannels():
            raise ValueError('truncated sample')
    return data


class Presentation:
    archived_evidence = False

    def send_header(self, name, value):
        if name == 'Content-Security-Policy':
            value += "; img-src 'self' blob:"
        return super().send_header(name, value)

    def do_GET(self):
        if not self.local():
            return self.write({'error': 'host rejected'}, status=403)
        url = urlsplit(self.path)
        try:
            if url.path == '/':
                page = sprint_page((BASE_WEB / 'index.html').read_bytes(), preview=self.archived_evidence)
                page = page.replace(b'W2.67-19', b'W2.67-21').replace(
                    '只读订阅 · 来源 LIVE'.encode(), '等待遥测来源'.encode(), 1).replace(
                    b'</head>', b'<link rel="stylesheet" href="/static/convergence.css">\n</head>', 1)
                return self.write(page, 'text/html; charset=utf-8')
            if url.path.startswith('/static/') and (name := url.path.removeprefix('/static/')) in ASSETS:
                return self.write(ASSETS[name].read_bytes(), asset_type(name))
            if url.path == '/api/w2/status':
                status = public_status(self.status_today())
                status['evidence_origin'] = 'ARCHIVE' if self.archived_evidence else 'LIVE' if status.get('source') == 'LIVE' else None
                return self.write(status)
            if url.path == SAMPLE_ROUTE:
                if url.query:
                    return self.write({'error': 'invalid sample request'}, status=400)
                return self.write(valid_sample(SAMPLE.read_bytes()), 'audio/wav')
            if url.path == '/api/w2/camera':
                if self.archived_evidence:
                    return self.write({'error': '归档样例无实时相机'}, status=404)
                query = parse_qs(url.query, strict_parsing=True, max_num_fields=1)
                run = self.bench.run.name
                if set(query) != {'run_id'} or query['run_id'] != [run] or not RUN_ID.fullmatch(run):
                    return self.write({'error': '相机运行已变化'}, status=409)
        except (OSError, ValueError, EOFError, wave.Error):
            message = '本机试听音频不可用' if url.path == SAMPLE_ROUTE else '工作台数据暂不可用'
            return self.write({'error': message}, status=503)
        return super().do_GET()


class Handler(Presentation, baseline.Handler):
    pass


def main(path):
    baseline.serve(path, handler_class=Handler, workbench_factory=baseline.base.Workbench)


if __name__ == '__main__':
    main(sys.argv[1])
