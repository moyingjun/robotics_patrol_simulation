"""Record the current C3 LIVE run with Windows Chrome and the existing C2 CDP client."""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import tempfile
from time import monotonic, sleep
from urllib.request import urlopen

from serve_live import newest_full

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "navigation_operator/tools"))
from cdp_client import CDP

CHROME = Path(r"C:\Program Files\Google\Chrome\Application\chrome.exe")
SNAPSHOT = """(() => {
    const get = id => document.getElementById(id);
    const text = id => get(id).textContent;
    const canvas = get('map');
    const camera = get('camera');
    const px = canvas.getContext('2d').getImageData(Math.floor(canvas.width / 2), Math.floor(canvas.height / 2), 1, 1).data;
    return {title: document.title, url: location.href, connection: text('connection'),
      run: text('run-id'), mission: text('mission'), position: text('position'),
      progress: text('progress-count'), camera_status: text('camera-status'),
      home: text('home-status'), inventory: text('inventory-counts'), identities: text('identity-count'),
      active: Array.from(document.querySelectorAll('#stations strong'), x => x.textContent).find(t => t.startsWith('采集中')),
      camera_width: camera.naturalWidth, canvas_painted: px[3] === 255,
      station_rows: get('stations').children.length, slot_rows: get('slots').children.length,
      identity_rows: get('identities').children.length, viewport: [innerWidth, innerHeight],
      no_horizontal_overflow: document.documentElement.scrollWidth <= innerWidth};
})()"""


def target(profile, chrome):
    deadline = monotonic() + 20
    port_file = profile / "DevToolsActivePort"
    while monotonic() < deadline:
        if chrome.poll() is not None:
            raise RuntimeError(f"Chrome exited {chrome.returncode}")
        if port_file.is_file():
            port = port_file.read_text(encoding="utf-8").splitlines()[0]
            with urlopen(f"http://127.0.0.1:{port}/json/list", timeout=2) as response:
                pages = json.load(response)
            return next(page["webSocketDebuggerUrl"] for page in pages if page["type"] == "page")
        sleep(0.1)
    raise TimeoutError("Chrome DevTools endpoint unavailable")


def capture(url, run, timeout):
    result = {"url": url, "samples": [], "screenshots": {}, "checks": {}}
    out = None
    proc = cdp = None
    try:
        with tempfile.TemporaryDirectory(prefix="c3_chrome_") as temp:
            profile = Path(temp)
            args = [str(CHROME), "--headless=new", "--disable-gpu", "--remote-debugging-port=0",
                    f"--user-data-dir={profile}", "--no-first-run", "--disable-background-networking",
                    "--window-size=1440,1050", "about:blank"]
            proc = subprocess.Popen(args, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                    creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
            try:
                cdp = CDP(target(profile, proc))
                cdp.send("Page.enable")
                cdp.send("Runtime.enable")
                cdp.send("Log.enable")
                cdp.navigate(url)
                end = monotonic() + timeout
                while monotonic() < end:
                    state = cdp.evaluate(SNAPSHOT)
                    if not state["run"]:
                        sleep(0.4)
                        continue
                    if run is None:
                        run = newest_full()
                    if run is None or state["run"] != run.name:
                        sleep(0.4)
                        continue
                    out = run / "chrome"
                    out.mkdir(exist_ok=True)
                    result["samples"].append(state)
                    if not result["checks"].get("button"):
                        x, y = cdp.evaluate("(() => {const r = document.querySelector('#show-plan').getBoundingClientRect(); return [r.x+r.width/2,r.y+r.height/2]})()")
                        cdp.mouse_click(x, y)
                        off = cdp.evaluate("document.querySelector('#show-plan').getAttribute('aria-pressed') === 'false'")
                        cdp.mouse_click(x, y)
                        on = cdp.evaluate("document.querySelector('#show-plan').getAttribute('aria-pressed') === 'true'")
                        result["checks"]["button"] = off and on
                    api = cdp.evaluate("fetch('/api/state').then(r=>r.json()).then(s=>({nav:s.nav_phase, path:s.trajectory?.length, active:s.active_observation?.station, home:s.home?.ok, live:s.live}))", await_promise=True)
                    shot = None
                    if "LIVE" in state["connection"] and state["camera_width"] and state["canvas_painted"]:
                        if api.get("nav") == "navigating" and (api.get("path") or 0) > 6:
                            shot = "01-navigating"
                        if state.get("active") and api.get("active"):
                            shot = f"02-observing-{api['active']}"
                        if state["slot_rows"] == 16 and state["identity_rows"] == 10 and state["progress"] == "4 / 4":
                            shot = "03-four-stations"
                            if api.get("home"):
                                shot = "04-home"
                                if "STOP 已确认" in state["home"]:
                                    shot = "05-stop"
                    elif "已归档" in state["connection"]:
                        shot = "06-archive"
                    if shot and shot not in result["screenshots"] and not (out / (shot + ".png")).exists():
                        cdp.screenshot(out / (shot + ".png"), full_page=shot in
                                       {"03-four-stations", "04-home", "05-stop", "06-archive"})
                        result["screenshots"][shot] = state
                        print(f"screenshot {shot}", flush=True)
                    if shot == "06-archive":
                        cdp.send("Emulation.setDeviceMetricsOverride", {"width": 412, "height": 915,
                                 "deviceScaleFactor": 1, "mobile": True})
                        sleep(0.6)
                        mobile = cdp.evaluate(SNAPSHOT)
                        cdp.screenshot(out / "07-mobile-archive.png", full_page=False)
                        result["screenshots"]["07-mobile-archive"] = mobile
                        result["checks"]["mobile_no_horizontal_overflow"] = mobile["no_horizontal_overflow"]
                        break
                    sleep(0.55)
                result["console_errors"] = [{"method": e["method"], "params": e.get("params")} for e in cdp.events
                                            if e.get("method") == "Runtime.exceptionThrown"
                                            or (e.get("method") == "Log.entryAdded" and
                                                e.get("params", {}).get("entry", {}).get("level") == "error")]
                result["checks"].update({
                    "title": bool(result["samples"]) and result["samples"][-1]["title"] == "仓库自主巡检 · C3 LIVE",
                    "live_navigation": "01-navigating" in result["screenshots"],
                    "four_live_observations": all(f"02-observing-obs_{station}" in result["screenshots"]
                                                  for station in ("A1", "A2", "B1", "B2")),
                    "home_and_inventory": any(key in result["screenshots"] for key in ("04-home", "05-stop")),
                    "stop": "05-stop" in result["screenshots"],
                    "archive": "06-archive" in result["screenshots"],
                    "console": not result["console_errors"],
                })
            finally:
                if cdp:
                    try:
                        cdp.send("Browser.close", timeout=3)
                    except Exception:
                        pass
                    cdp.close()
                if proc and proc.poll() is None:
                    proc.terminate()
                    proc.wait(timeout=10)
    except Exception as error:
        result["error"] = repr(error)
        print(result["error"], flush=True)
    finally:
        path = out or (run / "chrome" if run else HERE / "chrome_attempt")
        path.mkdir(parents=True, exist_ok=True)
        (path / "capture.json").write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    return int("error" in result or not all(result["checks"].values()))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default="http://127.0.0.1:8875/")
    parser.add_argument("--run", type=Path)
    parser.add_argument("--timeout", type=float, default=540)
    args = parser.parse_args()
    raise SystemExit(capture(args.url, args.run, args.timeout))
