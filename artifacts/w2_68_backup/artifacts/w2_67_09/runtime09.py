"""Resolve the frozen runtime and keep credentials outside the ROS namespace."""
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parents[1]
CLOSEOUT = PROJECT / "artifacts/w2_67_08R3_closeout"
sys.path.insert(0, str(CLOSEOUT))
from runtime import R3, R2
sys.path.insert(0, str(R3 / "candidate_console"))
W260 = PROJECT / "artifacts/w2_60_patrol_manager"
PORT = 8850
MODEL_KEYS = ("ANTHROPIC_BASE_URL", "ANTHROPIC_AUTH_TOKEN", "ANTHROPIC_API_KEY",
              "ANTHROPIC_DEFAULT_HAIKU_MODEL", "ANTHROPIC_DEFAULT_SONNET_MODEL")
