"""Generate the Chinese report from the exact archive closed by the launcher."""
import argparse
import json
from pathlib import Path
import sys


def main(archive, run_id, out):
    verified = False
    try:
        from evidence import emit
        archive = Path(archive).resolve()
        record = json.loads((archive / "launcher_result.json").read_text(encoding="utf-8"))
        # 先核对归档目录、运行编号和启动器终态，避免报告串轮。
        if (archive.name != run_id or record.get("run_id") != run_id
                or Path(record["dest"]).resolve() != archive
                or record.get("state") not in {"FINISHED", "FAILED"}):
            raise ValueError("运行归档与启动器终态不匹配")
        verified = True
        target, manifest, _ = emit(archive, out)
        print(f'巡检报告已生成：{target / "report_zh.md"}（{manifest["status"]}）', flush=True)
        return 0
    except Exception as error:
        print(f"巡检报告生成失败：{error}", file=sys.stderr, flush=True)
        # 报告写出失败时，仅在已确认归档归属的目录内生成兜底简报。
        if verified:
            try:
                fallback(archive, error)
            except Exception as fallback_error:
                print(f"兜底简报生成失败：{fallback_error}", file=sys.stderr, flush=True)
        return 1


def fallback(archive, error):
    from evidence import TASK_ID, _stop_evidence
    host = Path(__file__).resolve().parents[2] / "patrol_integration/integration/host"
    sys.path.insert(0, str(host))
    from acceptance_brief import brief, read, write

    stop = read(archive / "control/cancel_result.json")
    safety = _stop_evidence(stop)["status"] if stop.get("run_id", archive.name) == archive.name else "MISSING"
    links = []
    for root in sorted((archive / "tasks").glob("*")):
        if not root.is_dir() or not TASK_ID.fullmatch(root.name):
            continue
        # Preserve the earlier task brief and record the Collector failure separately.
        output = archive / "collector_fallback" / root.name
        brief(archive, root, safety, str(error), output=output)
        links.append(f"- [{root.name}]({root.name}/acceptance_brief.md)")
    folder = archive / "collector_fallback"
    folder.mkdir(exist_ok=True)
    write(folder / "report_zh.md", "\n".join([
        "# 巡检归档兜底简报", "", f"- 运行编号：{archive.name}",
        f"- 完整报告生成失败：{error}", f"- 安全停稳：{safety}", "",
        *(links or ["没有可列出的任务目录。"]), ""]))
    print(f"已保存兜底简报：{folder / 'report_zh.md'}", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="从已收栈运行归档生成中文巡检报告")
    parser.add_argument("archive")
    parser.add_argument("run_id")
    parser.add_argument("out")
    args = parser.parse_args()
    sys.exit(main(args.archive, args.run_id, args.out))
