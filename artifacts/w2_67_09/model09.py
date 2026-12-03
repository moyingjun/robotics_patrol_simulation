"""Read the existing Messages-compatible profile without persisting credentials."""
from datetime import datetime, timezone
import json
import os
import re
from urllib.error import HTTPError, URLError
from urllib.parse import urlsplit
from urllib.request import HTTPRedirectHandler, Request, build_opener

from pathlib import Path

HERE = Path(__file__).resolve().parent


class NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        return None


def record(row):
    path = HERE / "raw/model-calls.jsonl"
    with path.open("a", encoding="utf-8") as log:
        log.write(json.dumps({"utc": datetime.now(timezone.utc).isoformat(), **row},
                             ensure_ascii=False, allow_nan=False) + "\n")


def interpret(instruction, audit=record):
    base = os.getenv("ANTHROPIC_BASE_URL", "").rstrip("/")
    token = os.getenv("ANTHROPIC_AUTH_TOKEN") or os.getenv("ANTHROPIC_API_KEY")
    model = os.getenv("ANTHROPIC_DEFAULT_HAIKU_MODEL") or os.getenv("ANTHROPIC_DEFAULT_SONNET_MODEL")
    if (base == "https://api.xiaomimimo.com/anthropic" and token
            and token.startswith(("tp-", "ttp-"))):
        base = "https://token-plan-cn.xiaomimimo.com/anthropic"
    parts = urlsplit(base)
    if (not token or not model or not parts.hostname or parts.username or parts.password
            or parts.query or parts.fragment or parts.scheme != "https"
            and parts.hostname not in {"localhost", "127.0.0.1", "::1"}):
        return {"ok": False, "reason": "provider_not_configured"}
    if not isinstance(instruction, str) or not 1 <= len(instruction.strip()) <= 200:
        return {"ok": False, "reason": "invalid_instruction"}
    schema = """你是仓储巡检系统的意图解析器。只返回一个 JSON 对象，无 Markdown。
字段严格为 task_type（恒为 inspect_inventory），targets（筛选数组，每项包含 rack=A1/A2/B1/B2、zone=A/B、level=1/2 或 slot_id；一个或多个字段），
return_home（布尔，用户要求回 HOME 时 true），require_confirmation（恒为 true），
order（shortest 或 nearest），checks（只允许 occupancy、identity、anomaly，按用户要求，未指定则三项）。
不要输出坐标、路线、货物 ID、代码、执行指令或确认 ID。无法解析时返回 {}。"""
    schema += """界面货架 A=内部 A1（日用家居），B=内部 A2（办公用品），C=内部 B2（工具耗材），D=内部 B1（常温食品）。targets 的 rack 和 slot_id 使用内部编号。用户指定界面货位时只将开头的货架字母映射为内部编号，例如 B-L1-C2 转为 A2-L1-C2，D-L2-C1 转为 B1-L2-C1。全仓巡检应列出四个内部 rack。"""
    endpoint = (base if base.endswith("/v1") else base + "/v1") + "/messages"
    payload = {"model": model, "max_tokens": 512, "temperature": 0, "system": schema,
               "messages": [{"role": "user", "content": instruction.strip()}]}
    if parts.hostname in ("api.xiaomimimo.com", "token-plan-cn.xiaomimimo.com") and model.startswith("mimo-v2.6-"):
        payload["thinking"] = {"type": "disabled"}
    try:
        request = Request(endpoint, data=json.dumps(payload, ensure_ascii=False).encode("utf-8"),
                          headers={"Authorization": "Bearer " + token, "anthropic-version": "2023-06-01",
                                   "Content-Type": "application/json"}, method="POST")
        with build_opener(NoRedirect()).open(request, timeout=14) as reply:
            remote = json.loads(reply.read(131072))
            audit({"http_status": reply.status, "result": "provider_response",
                    "model": str(remote.get("model", model))[:120],
                    "usage": {k: v for k, v in (remote.get("usage") or {}).items()
                              if k in {"input_tokens", "output_tokens"} and type(v) is int}})
        content = "".join(b.get("text", "") for b in remote.get("content", []) if b.get("type") == "text")
        candidate = json.loads(re.sub(r"^\s*[\x60]{3}(?:json)?\s*|\s*[\x60]{3}\s*$", "", content.strip()))
        return {"ok": True, "candidate": candidate}
    except HTTPError as error:
        audit({"http_status": error.code, "result": "provider_error"})
        return {"ok": False, "reason": "provider_http_error", "http_status": error.code}
    except (OSError, URLError, ValueError, TypeError, KeyError, AttributeError):
        audit({"result": "provider_response_unusable"})
    return {"ok": False, "reason": "provider_response_unusable"}
