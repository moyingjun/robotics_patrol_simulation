"""Generate the Chinese report from the exact archive closed by the launcher."""
import json
from pathlib import Path
import sys

from evidence import emit


def main(archive, run_id, out):
    try:
        archive = Path(archive).resolve()
        record = json.loads((archive / "launcher_result.json").read_text(encoding="utf-8"))
        if (archive.name != run_id or record.get("run_id") != run_id
                or Path(record["dest"]).resolve() != archive
                or record.get("state") not in {"FINISHED", "FAILED"}):
            raise ValueError("运行归档与启动器终态不匹配")
        target, manifest, _ = emit(archive, out)
        print(f'巡检报告已生成：{target / "report_zh.md"}（{manifest["status"]}）', flush=True)
        return 0
    except (OSError, ValueError, TypeError, KeyError) as error:
        print(f"巡检报告生成失败：{error}", file=sys.stderr, flush=True)
        return 1


if __name__ == "__main__":
    sys.exit(main(*sys.argv[1:]))
