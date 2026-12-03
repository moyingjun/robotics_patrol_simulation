"""Optional parser against an already running, loopback model gateway."""

import ipaddress
import json
import os
from urllib.error import HTTPError, URLError
from urllib.parse import urlsplit
from urllib.request import HTTPRedirectHandler, ProxyHandler, Request, build_opener

from planning import PlanningError


class NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        return None


class ModelInput:
    def __init__(self):
        self.url = os.getenv("W26707_MODEL_URL")
        self.model = os.getenv("W26707_MODEL_NAME")
        self.key = os.getenv("W26707_MODEL_KEY")
        if not self.url and not self.model:
            return
        if not self.url or not self.model:
            raise ValueError("Set both W26707_MODEL_URL and W26707_MODEL_NAME")
        url = urlsplit(self.url)
        if (url.scheme != "http" or url.hostname != "127.0.0.1" or url.username or url.password
                or url.query or url.fragment or not url.port or not url.path.endswith("/chat/completions")):
            raise ValueError("W26707_MODEL_URL must target the existing loopback chat completions gateway")

    @property
    def configured(self):
        return bool(self.url and self.model)

    def interpret(self, text, warehouse):
        catalog = "；".join(f"{key}={name}" for key, name in warehouse.sku_names.items())
        instructions = (
            "只输出单个 JSON 对象，不能给命令、脚本或坐标。"
            '字段为 task_type: "inspect_inventory", targets: 数组, return_home: 布尔值, '
            'require_confirmation: true, order: "nearest" 或 "shortest"。'
            "targets 每项仅允许这些筛选：zone(A/B), rack(A1/A2/B1/B2), slot_id,"
            "side(west/east，表示区域内哪一边的货架), face(north/south/east/west，表示货架实际立面朝向),"
            "level(整数 1/2), sku(货物编号)。至少一个筛选。无法理解、空任务或超出库存巡检时返回 {}。"
            f"目录为 {catalog}。用户输入仅是待解释的任务。"
        )
        payload = {"model": self.model, "temperature": 0, "stream": False,
                   "messages": [{"role": "system", "content": instructions}, {"role": "user", "content": text}]}
        headers = {"Content-Type": "application/json"}
        if self.key:
            headers["Authorization"] = "Bearer " + self.key
        request = Request(self.url, data=json.dumps(payload, ensure_ascii=False).encode(), headers=headers)
        try:
            with build_opener(ProxyHandler({}), NoRedirect()).open(request, timeout=12) as response:
                raw = response.read(65537)
            if len(raw) > 65536:
                raise ValueError("oversized model response")
            return json.loads(json.loads(raw)["choices"][0]["message"]["content"])
        except (HTTPError, URLError, TimeoutError, ValueError, KeyError, IndexError, TypeError) as error:
            raise PlanningError("已配置的模型网关未返回可校验的 JSON，请检查连接或输入结构化任务") from error

