"""Generate the Chinese report from the exact archive closed by the launcher."""
import argparse
import json
import os
from pathlib import Path
import sys

PROTECTED_ARCHIVE_ROOTS = (
    Path("D:/毕业设计_归档"),
    Path("D:/robotics_patrol_archive"),
    Path("/mnt/d/毕业设计_归档"),
    Path("/mnt/d/robotics_patrol_archive"),
)


def _norm_path_str(value) -> str:
    return str(value).replace("\\", "/").rstrip("/")


def is_protected_archive(path: Path) -> bool:
    resolved = Path(os.path.abspath(str(path)))
    roots = list(PROTECTED_ARCHIVE_ROOTS)
    extra = os.environ.get("REPORT_HANDOFF_READONLY_ROOTS", "")
    for item in extra.split(os.pathsep):
        if item.strip():
            roots.append(Path(item.strip()))
    res_cf = _norm_path_str(resolved).casefold()
    for root in roots:
        root_cf = _norm_path_str(os.path.abspath(str(root))).casefold()
        if res_cf == root_cf or res_cf.startswith(root_cf + "/"):
            return True
    return False


def _dest_matches(record_dest: str, archive: Path, expected_dest=None) -> bool:
    if expected_dest is not None:
        return _norm_path_str(record_dest) == _norm_path_str(expected_dest)
    return Path(record_dest).resolve() == archive


def main(archive, run_id, out, *, expected_dest=None, fallback_out=None):
    verified = False
    archive_path = Path(archive).resolve() if archive else None
    out_path = Path(out).resolve() if out else None
    fb_path = Path(fallback_out).resolve() if fallback_out else None
    try:
        if not out:
            raise ValueError("必须显式提供独立输出目录 out")
        if is_protected_archive(out_path):
            raise ValueError(f"拒绝向只读规范归档写入报告输出：{out_path}")
        if fb_path is not None and is_protected_archive(fb_path):
            raise ValueError(f"拒绝向只读规范归档写入兜底输出：{fb_path}")

        from evidence import emit
        archive = archive_path
        record = json.loads((archive / "launcher_result.json").read_text(encoding="utf-8"))
        # 先核对归档目录、运行编号和启动器终态，避免报告串轮。
        if (archive.name != run_id or record.get("run_id") != run_id
                or not _dest_matches(record.get("dest", ""), archive, expected_dest=expected_dest)
                or record.get("state") not in {"FINISHED", "FAILED"}):
            raise ValueError("运行归档与启动器终态不匹配")
        verified = True
        target, manifest, _ = emit(archive, out_path)
        print(f'巡检报告已生成：{target / "report_zh.md"}（{manifest["status"]}）', flush=True)
        return 0
    except Exception as error:
        print(f"巡检报告生成失败：{error}", file=sys.stderr, flush=True)
        # 报告写出失败时，仅在已确认归档归属且目标可写时生成兜底简报；绝不向只读规范归档回写。
        if verified:
            try:
                target_fb = fb_path
                if target_fb is None and is_protected_archive(archive_path):
                    if out_path is None or is_protected_archive(out_path):
                        raise ValueError("规范归档只读：拒绝在归档内生成 collector_fallback，请提供独立输出目录")
                    target_fb = out_path / run_id / "collector_fallback"
                fallback(archive_path, error, fallback_dir=target_fb)
            except Exception as fallback_error:
                print(f"兜底简报生成失败：{fallback_error}", file=sys.stderr, flush=True)
        return 1


def fallback(archive, error, *, fallback_dir=None):
    archive = Path(archive).resolve()
    folder = Path(fallback_dir).resolve() if fallback_dir is not None else (archive / "collector_fallback")
    if is_protected_archive(folder):
        raise ValueError(f"拒绝向只读规范归档写入兜底简报：{folder}")

    from evidence import TASK_ID, _stop_evidence
    host = Path(__file__).resolve().parents[2] / "patrol_integration/integration/host"
    sys.path.insert(0, str(host))
    from acceptance_brief import brief, read, write

    stop = read(archive / "control/cancel_result.json")
    safety = _stop_evidence(stop)["status"] if stop.get("run_id", archive.name) == archive.name else "MISSING"
    links = []
    folder.mkdir(parents=True, exist_ok=True)
    for root in sorted((archive / "tasks").glob("*")):
        if not root.is_dir() or not TASK_ID.fullmatch(root.name):
            continue
        # Preserve the earlier task brief and record the Collector failure separately.
        output = folder / root.name
        brief(archive, root, safety, str(error), output=output)
        links.append(f"- [{root.name}]({root.name}/acceptance_brief.md)")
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
    parser.add_argument("--expected-dest", default=None, help="历史迁移运行在 launcher_result.json 中登记的原 dest 路径")
    parser.add_argument("--fallback-out", default=None, help="独立的兜底简报输出目录（严禁指向只读规范归档）")
    args = parser.parse_args()
    sys.exit(main(args.archive, args.run_id, args.out,
                  expected_dest=args.expected_dest, fallback_out=args.fallback_out))
