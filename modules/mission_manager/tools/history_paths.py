"""Resolve W2.60 evidence without falling back to the retired source tree."""
import os
from pathlib import Path
import re
import stat
import sys

ARCHIVE = Path("D:/robotics_patrol_archive" if os.name == "nt" else "/mnt/d/robotics_patrol_archive")
CANONICAL = ARCHIVE / "legacy_runs_20261203/w2_60_patrol_manager/runs"
REUSED_ID = "w260_20261122_131116_web047f"
REUSED = ARCHIVE / "w2_60" / REUSED_ID
WORKING = ARCHIVE.parent / "毕业设计_治理恢复点/W2.70.1/W260-copy-restore-b2d7f054a2/working-copy"


def valid_id(value):
    return bool(re.fullmatch(r"w260(?:r1)?_[A-Za-z0-9_-]{1,96}", value or ""))


def archive_run(run_id):
    if not valid_id(run_id):
        return None
    path = REUSED if run_id == REUSED_ID else CANONICAL / run_id
    return path if path.is_dir() else None


def archive_runs():
    for entry in CANONICAL.glob("w260*"):
        if entry.name != REUSED_ID and valid_id(entry.name) and entry.is_dir():
            yield entry
    if REUSED.is_dir():
        yield REUSED


def score_output(run, target):
    target = Path(target).resolve()
    parts = tuple(part.casefold() for part in target.parts)
    if (target.is_relative_to(Path(run).resolve()) or target.is_relative_to(ARCHIVE.resolve())
            or target.is_relative_to(WORKING.resolve()) or "runs" in parts
            or "working-copy" in parts or "robotics_patrol_archive" in parts):
        raise ValueError("评分输出须位于独立 output，不能写入历史运行或工作副本")
    return target


def check_owned_tree(root, *, descend=True):
    for entry in (root, *root.parents):
        info = entry.lstat()
        if stat.S_ISLNK(info.st_mode) or getattr(info, "st_file_attributes", 0) & 1024:
            raise ValueError(f"运行路径含链接：{entry}")
    if not descend:
        return
    def fail(error):
        raise error

    for folder, dirs, files in os.walk(root, onerror=fail):
        for name in dirs + files:
            entry = Path(folder) / name
            info = entry.lstat()
            if (stat.S_ISLNK(info.st_mode) or getattr(info, "st_file_attributes", 0) & 1024
                    or (name in files and (not stat.S_ISREG(info.st_mode) or info.st_nlink != 1))):
                raise ValueError(f"工作副本含链接、硬链接或特殊文件：{entry}")


def resume_run(run_id, *, check_files=True):
    if not valid_id(run_id):
        raise ValueError("无效 run_id")
    path = WORKING / run_id
    if not path.is_dir() or not (path / "manager/mission_state.json").is_file():
        raise ValueError("续跑需要已恢复的独立 working-copy 及其任务检查点")
    check_owned_tree(path, descend=check_files)
    return path


if __name__ == "__main__":
    try:
        if len(sys.argv) != 3:
            raise ValueError("用法：history_paths.py read|resume|new RUN_ID")
        op, run_id = sys.argv[1:]
        if op == "new":
            if not valid_id(run_id) or archive_run(run_id):
                raise ValueError("无效或已归档的运行编号")
            root = Path(__file__).resolve().parents[1]
            out = root / "runs" / run_id
            if out.exists() or out.is_symlink():
                raise ValueError("新运行目录已存在")
            check_owned_tree(out.parent if out.parent.exists() else root, descend=False)
        else:
            out = {"read": archive_run, "resume": resume_run}[op](run_id)
        if out is None:
            raise ValueError("归档中没有该运行")
        print(out)
    except (OSError, ValueError, KeyError) as error:
        sys.exit(str(error))

