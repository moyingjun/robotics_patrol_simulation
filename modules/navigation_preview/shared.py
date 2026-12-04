"""Paths, wire limits and the private RPC for the isolated candidate."""
import json
from pathlib import Path
import socket
import sys

HERE = Path(__file__).resolve().parent
ARTIFACTS = HERE.parent
P1 = ARTIFACTS / "simulation_standby"
P2 = ARTIFACTS / "navigation_behavior"
R3 = ARTIFACTS / "control_validation"
PORT = 8873
sys.path.insert(0, str(P1))

from common import atomic_json, read_json


def rpc(socket_path, request, timeout=18):
    with socket.socket(socket.AF_UNIX) as wire:
        wire.settimeout(timeout)
        wire.connect(str(socket_path))
        wire.sendall((json.dumps(request, ensure_ascii=False, allow_nan=False)+"\n").encode())
        with wire.makefile("rb") as response:
            return json.loads(response.readline(1024*1024))
