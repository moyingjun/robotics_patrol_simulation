"""Send only planning text to the configured model; retain no credentials or content."""
from datetime import datetime, timezone
import json
import os
from pathlib import Path
from urllib.error import HTTPError, URLError
from urllib.parse import urlsplit
from urllib.request import Request, build_opener

from runtime10 import HERE, PROJECT
from runtime09 import MODEL_KEYS
from model09 import NoRedirect

SYSTEM = """只输出 JSON 对象，唯一字段为 instruction。把用户的中文仓库巡检请求规范化成一条中文指令。
逐项保留用户原意：区域、货架、货位、楼层、准确数量或至少数量、随机抽取、随机访问顺序、随机种子、
异常筛选、异常或失败优先、距离最近、跳过已完成、HOME、全覆盖、显式访问顺序。
数量表达统一为“随机抽取 N 个货位”“至少 N 个货位”等，种子写“随机种子 N”，归位写“返回 HOME”。
不推断货位和坐标，不输出权限、代码、导航指令或确认。不改变、增加、删除业务约束。无效请求返回 {}。"""


def load_local_profile():
    config = Path.home() / ".claude/settings.json"
    if not config.is_file():
        config = PROJECT.parents[2] / ".claude/settings.json"
    try:
        env = json.loads(config.read_text(encoding="utf-8")).get("env", {})
    except (OSError, ValueError, TypeError, AttributeError):
        return
    if isinstance(env, dict):
        for name in MODEL_KEYS:
            value = env.get(name)
            if isinstance(value, str) and value:
                os.environ.setdefault(name, value)


def log(**row):
    with (HERE / "raw/model10-calls.jsonl").open("a", encoding="utf-8") as f:
        f.write(json.dumps({"utc": datetime.now(timezone.utc).isoformat(), **row}, ensure_ascii=False) + "\n")


def interpret(instruction):
    if type(instruction) is not str or not 1 <= len(instruction.strip()) <= 200:
        return {"ok": False, "reason": "invalid_instruction"}
    base = os.getenv("ANTHROPIC_BASE_URL", "").rstrip("/")
    bearer = os.getenv("ANTHROPIC_AUTH_TOKEN")
    key = os.getenv("ANTHROPIC_API_KEY")
    model = os.getenv("ANTHROPIC_DEFAULT_HAIKU_MODEL") or os.getenv("ANTHROPIC_DEFAULT_SONNET_MODEL")
    try:
        url = urlsplit(base)
        if not (url.hostname and (url.scheme == "https" or url.scheme == "http"
                                  and url.hostname in {"localhost", "127.0.0.1", "::1"})
                and not (url.username or url.password or url.query or url.fragment) and model and (bearer or key)):
            return {"ok": False, "reason": "provider_not_configured"}
        endpoint = (base if base.endswith("/v1") else base + "/v1") + "/messages"
        provider = {"Authorization": f"Bearer {bearer}"} if bearer else {"x-api-key": key}
        body = {"model": model, "max_tokens": 512, "temperature": 0, "system": SYSTEM,
                "messages": [{"role": "user", "content": instruction}]}
        req = Request(endpoint, json.dumps(body, ensure_ascii=False).encode("utf-8"), headers={
            **provider, "anthropic-version": "2023-06-01", "Content-Type": "application/json"}, method="POST")
        with build_opener(NoRedirect()).open(req, timeout=14) as response:
            status = response.status
            payload = json.loads(response.read(131072))
        parts = payload["content"]
        text = "".join(part["text"] for part in parts if part["type"] == "text").strip()
        if text.startswith("```"):
            lines = text.splitlines()
            if lines[-1] == "```":
                text = "\n".join(lines[1:-1])
        candidate = json.loads(text)
        valid = (type(candidate) is dict and set(candidate) == {"instruction"}
                 and type(candidate["instruction"]) is str and 1 <= len(candidate["instruction"]) <= 200)
        log(http_status=status, result="structured_response" if valid else "unusable_response",
            response_model=str(payload.get("model", ""))[:100])
        return {"ok": True, "candidate": candidate} if valid else {"ok": False, "reason": "invalid_response"}
    except HTTPError as exc:
        log(http_status=exc.code, result="provider_error")
    except (OSError, URLError, ValueError, TypeError, KeyError):
        log(result="provider_response_unusable")
    return {"ok": False, "reason": "provider_response_unusable"}
