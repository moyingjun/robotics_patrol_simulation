"""Read-only data and static mounts for the frozen W2.67 UI."""

from __future__ import annotations

import math
from datetime import datetime, timezone
from pathlib import Path

UI_ROOT = Path(__file__).resolve().parents[2] / "ui_prototype"
ASSETS = {
    "index.html", "css/console.css", "js/adapters.js", "js/app.js", "js/camera.js",
    "js/gamepad.js", "js/keyboard.js", "js/map-data.js", "js/map-engine.js",
    "js/live-binding.js", "js/stop_evidence.js",
}


def ui_asset(path):
    if path == "/live/":
        return UI_ROOT / "index.html"
    if path == "/mock/":
        return UI_ROOT / "index.html"
    for base in ("/live/", "/mock/"):
        if path.startswith(base):
            key = path[len(base):]
            if key in ASSETS:
                if base == "/live/" and key == "js/app.js":
                    key = "js/live-binding.js"
                return UI_ROOT / key
    return None


def clean_telemetry(value):
    if isinstance(value, dict):
        return {key: clean_telemetry(item) for key, item in value.items()}
    if isinstance(value, list):
        return [clean_telemetry(item) for item in value]
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


def supervisor_age(stamp, now=None):
    try:
        at = datetime.fromisoformat(stamp)
        age = ((now or datetime.now(timezone.utc)) - at).total_seconds()
    except (ValueError, TypeError, OverflowError):
        return None
    return age if age >= 0 else None

